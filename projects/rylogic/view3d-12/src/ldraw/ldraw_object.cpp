//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/ldraw/ldraw_object.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/material/material_pbr.h"
#include "pr/view3d-12/material/material_simple.h"
#include "pr/view3d-12/material/components/shader_overlays.h"
#include "pr/view3d-12/model/animation.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/scene/cloud_sky.h"
#include "pr/view3d-12/shaders/shader_procedural.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/utility/diagnostics.h"
#include "pr/view3d-12/utility/pipe_state.h"

namespace pr::rdr12::ldraw
{
	#if PR_DBG
	#define PR_LDR_CALLSTACKS 0
	struct LeakedLdrObjects
	{
		struct RecentlyDeceased { string32 m_name; LdrObject const* ptr; };
		std::unordered_set<LdrObject const*> m_ldr_objects;
		std::deque<RecentlyDeceased> m_obituaries;
		std::string m_call_stacks;
		std::mutex m_mutex;

		LeakedLdrObjects()
			:m_ldr_objects()
			, m_mutex()
		{
		}
		~LeakedLdrObjects()
		{
			if (m_ldr_objects.empty()) return;

			size_t const msg_max_len = 1000;
			std::string msg = "Leaked LdrObjects detected:\n";
			for (auto ldr : m_ldr_objects)
			{
				msg.append(ldr->TypeAndName()).append("\n");
				if (msg.size() > msg_max_len)
				{
					msg.resize(msg_max_len - 3);
					msg.append("...");
					break;
				}
			}

			PR_ASSERT(1, m_ldr_objects.empty(), msg.c_str());
		}
		void add(LdrObject const* ldr)
		{
			std::lock_guard<std::mutex> lock(m_mutex);
			m_ldr_objects.insert(ldr);
		}
		void remove(LdrObject const* ldr)
		{
			#if PR_LDR_CALLSTACKS
			#pragma message(PR_LINK "note: ************************************************** PR_LDR_CALLSTACKS enabled")
			m_call_stacks.append(FmtS("[%p] %s\n", ldr, ldr->TypeAndName().c_str()));
			pr::DumpStack([&](auto& sym, auto& file, int line) { m_call_stacks.append(FmtS("%s(%d): %s\n", file.c_str(), line, sym.c_str())); }, 2U, 50U);
			m_call_stacks.append("\n");
			#endif

			std::lock_guard<std::mutex> lock(m_mutex);
			m_ldr_objects.erase(ldr);
			m_obituaries.push_front(RecentlyDeceased{ .m_name = ldr->m_name, .ptr = ldr });
			for (; m_obituaries.size() > 20; m_obituaries.pop_back()) {}
		}
		void check(LdrObject const* ldr)
		{
			std::lock_guard<std::mutex> lock(m_mutex);
			if (m_ldr_objects.contains(ldr)) return;
			if (auto ded = std::ranges::find_if(m_obituaries, [=](RecentlyDeceased const& rd) { return rd.ptr == ldr; }); ded != end(m_obituaries))
				throw std::runtime_error(std::format("Use of recently deleted object {}", ded->m_name));
		}
	} g_ldr_object_tracker;
	#endif

	// Validate an ldr object pointer
	void Validate(LdrObject const* object)
	{
		if (object == nullptr)
			throw std::runtime_error("object pointer is null");

		#if PR_DBG
		g_ldr_object_tracker.check(object);
		#endif
	}

	// Return the index of the visible child at 'time_s' given 'frame_count' children. Returns -1 if there are no children.
	int Flipbook::FrameIndex(double time_s, int frame_count) const
	{
		// A flipbook without frames has nothing to show. Parsing guarantees a valid rate and style.
		assert(m_frame_rate > 0.0 && m_style != EAnimStyle::Continuous && "Invalid flipbook");
		if (frame_count == 0)
			return -1;

		// Map the time into the duration of the frame sequence, then convert to a frame index.
		// The small bias stops times that are exact frame boundaries (e.g. k / frame_rate) from rounding down to the previous frame.
		// The clamp handles the end time of the sequence, which is the end of the last frame rather than the start of another.
		auto duration_s = frame_count / m_frame_rate;
		auto time = AdjTime(time_s, TimeRange{ 0.0, duration_s }, m_style);
		auto index = static_cast<int>(std::floor(time * m_frame_rate + 1e-6));
		return std::clamp(index, 0, frame_count - 1);
	}
	double Flipbook::Duration(int frame_count) const
	{
		// 'NoAnimation' always shows the first frame, so no time is needed to see the others.
		assert(m_frame_rate > 0.0 && m_style != EAnimStyle::Continuous && "Invalid flipbook");
		switch (m_style)
		{
			case EAnimStyle::NoAnimation:
			{
				return 0.0;
			}
			case EAnimStyle::Once:
			case EAnimStyle::Repeat:
			case EAnimStyle::PingPong:
			{
				return frame_count / m_frame_rate;
			}
			default:
			{
				throw std::runtime_error("Unsupported flipbook animation style");
			}
		}
	}

	LdrObject::LdrObject(ELdrObject type, LdrObject* parent, Guid const& context_id)
		: RdrInstance()
		, m_o2p(m4x4::Identity())
		, m_type(type)
		, m_parent(parent)
		, m_child() // Populated by the ParseParams object (it holds a reference as 'm_objects')
		, m_name()
		, m_context_id(context_id)
		, m_base_colour(Colour32White)
		, m_group_tint(Colour32White)
		, m_root_anim()
		, m_flipbook()
		, m_anim_time_s()
		, m_bbox_instance()
		, m_screen_space()
		, m_flags_local(ELdrFlags::None)
		, m_flags_recursive(ELdrFlags::Invalidated)
		, m_user_data()
	{
		m_i2w = m4x4::Identity();
		m_colour = m_base_colour;
		m_emissive = 1.0f;
		m_soft_depth = 0.0f;
		m_additive = 0.0f;
		PR_EXPAND(PR_DBG, g_ldr_object_tracker.add(this));
	}
	LdrObject::~LdrObject()
	{
		PR_EXPAND(PR_DBG, g_ldr_object_tracker.remove(this));
	}

	// Return the declaration name of this object
	string32 LdrObject::TypeAndName() const
	{
		return string32(ELdrObject_::ToStringA(m_type)).append(" ").append(m_name);
	}

	// Return the full name (address) of this object
	string32 LdrObject::FullName() const
	{
		string32 parent = m_parent ? m_parent->FullName() : "";
		return parent.append(parent.empty() ? "" : ".").append(m_name);
	}

	
	// Add 'obj' recursively to the scene for renderering
	void LdrObject::AddToScene(Scene& scene, m4x4 const& p2w, ELdrFlags parent_flags)
	{
		// Notes:
		//  - The 'OnAddToScene' event can change 'm_i2w'. The local 'i2w' variable is used so that parenting is unaffected.
		//  - The decision to include or remove root motion for animated models is handled in the pose/animator. The 'i2w' is
		//    always the animation origin from the instance's point of view. That's why there is no 'if (m_pose) ...'
		//  - Simple root animation is just a modification to the 'i2w' transform, it's orthogonal to animation.
		//  - A model can have a 'm_m2root' transform that locates the model in root space. This is mainly for multi-part models.

		// Set the instance to world.
		auto i2w = p2w * m_o2p; // = this LdrObject's position in world space
		if (m_root_anim) i2w *= m_root_anim.RootToAnim(m_anim_time_s); // = this LdrObject's position in world space, adjusted by the simple root animation
		m_i2w = i2w; // Set the i2w for rendering

		// Combine recursive flags
		auto flags = Flags() | (parent_flags & (ELdrFlags::Hidden | ELdrFlags::Wireframe | ELdrFlags::NonAffine | ELdrFlags::HideWhenNotAnimating));

		// Allow the object to change it's transform just before rendering
		OnAddToScene(*this, scene);

		// Trap non-affine transforms
		#if PR_DBG
		if (!IsAffine(m_i2w) && !AllSet(flags, ELdrFlags::NonAffine))
		{
			_CrtDbgBreak();
			assert(false && "Invalid instance transform");
		}
		#endif

		// Decide if this object should be added to the scene
		auto is_hidden =
			AllSet(flags, ELdrFlags::Hidden) ||
			(AllSet(flags, ELdrFlags::Animated | ELdrFlags::HideWhenNotAnimating) && !IsAnimating());

		// Add the instance to the scene draw list
		if (m_model && !is_hidden)
		{
			// Could add occlusion culling here...
			scene.AddInstance(*this);
		}

		// Light source objects shade the frame with their light placed by the object's world transform
		if (m_type == ELdrObject::LightSource && !is_hidden)
		{
			auto light = m_user_data.get<Light>();
			light.m_position = m_i2w * light.m_position;
			light.m_direction = Normalise(m_i2w * light.m_direction);
			scene.AddFrameLight(light);
		}

		// A visible sky object also shades the frame with its cloud shadows. The object's owner stores the sky's interface in the user data.
		if (!is_hidden && m_user_data.has<ICloudSky const*>())
			scene.CloudSky(m_user_data.get<ICloudSky const*>());

		// Rinse and repeat for all children. A flipbook hides all but the active frame for this render only, so persistent visibility is unchanged.
		auto active_frame = m_flipbook ? m_flipbook.FrameIndex(m_anim_time_s, isize(m_child)) : -1;
		for (int i = 0; auto& child : m_child)
		{
			auto is_inactive_frame = m_flipbook && i != active_frame;
			child->AddToScene(scene, i2w, is_inactive_frame ? flags | ELdrFlags::Hidden : flags);
			++i;
		}
	}

	// Recursively add this object using 'bbox_model' instead of its
	// actual model, located and scaled to the transform and bbox of this object
	void LdrObject::AddBBoxToScene(Scene& scene, m4x4 const& p2w, ELdrFlags parent_flags)
	{
		// 'i2w' is the transform inherited by children.
		// 'bbox2w' is the transform for the bbox:
		//   - Static bboxes start in model-buffer space, so they pass through m_m2root, optional pose root motion, and i2w.
		//   - Skinned bboxes are already current-pose object/root-space bounds, so they only pass through i2w.
		//   - 'm_root_anim.RootToAnim(m_anim_time_s)' is already included in i2w because it is an instance-space offset.

		// Get the 'instance to world' transform
		auto i2w = p2w * m_o2p; // = this LdrObject's position in world space
		if (m_root_anim) i2w *= m_root_anim.RootToAnim(m_anim_time_s); // = this LdrObject's position in world space, adjusted by the simple root animation

		// Combine recursive flags
		auto flags = Flags() | (parent_flags & (ELdrFlags::Hidden | ELdrFlags::Wireframe | ELdrFlags::NonAffine));
		auto is_hidden =
			AnySet(flags, ELdrFlags::Hidden | ELdrFlags::SceneBoundsExclude) ||
			(AllSet(flags, ELdrFlags::Animated | ELdrFlags::HideWhenNotAnimating) && !IsAnimating());

		// Add the bbox instance to the scene draw list
		if (m_model && !is_hidden)
		{
			// If the model is skinned, then we need the cached current-pose object/root-space bbox.
			auto skinned_bbox = m_pose && m_model->m_skin
				? m_model->rdr().SkinnedModelBBox(*m_model.get(), *m_pose.get())
				: std::optional<BBox>{};

			// Get the 'bbox to world' transform
			auto bbox2w = m4x4::Identity();
			if (skinned_bbox)
			{
				bbox2w = i2w * BBoxTransform(*skinned_bbox); // Skinned bbox is already in current-pose object/root space.
			}
			else
			{
				auto bbox2o = BBoxTransform(m_model->m_bbox);       // Transform points in a unit cube into "model verts" space
				bbox2o = m_model->m_m2root * bbox2o;                // Transform points in "model_verts" space to model_origin space
				if (m_pose) bbox2o = m_pose->RootToAnim() * bbox2o; // Transform points in "model_origin" space to the animated position of the model origin
				bbox2w = i2w * bbox2o;                              // Transform points in the animated position of the model origin to world space
			}

			PR_ASSERT(PR_DBG, AllSet(flags, ELdrFlags::NonAffine) || IsAffine(bbox2w), "Invalid instance transform");

			// 'BBoxModel' is a unit cube. 'bbox2w' maps that cube to this object's world-space bbox.
			ResourceFactory factory(scene.rdr());
			m_bbox_instance.m_model = factory.CreateModel(EStockModel::BBoxModel);
			m_bbox_instance.m_i2w = bbox2w;
			scene.AddInstance(m_bbox_instance);
		}

		// Repeat for all children. Inactive flipbook frames are hidden, matching AddToScene.
		auto active_frame = m_flipbook ? m_flipbook.FrameIndex(m_anim_time_s, isize(m_child)) : -1;
		for (int i = 0; auto& child : m_child)
		{
			auto is_inactive_frame = m_flipbook && i != active_frame;
			child->AddBBoxToScene(scene, i2w, is_inactive_frame ? flags | ELdrFlags::Hidden : flags);
			++i;
		}
	}

	// Get the first child object of this object that matches 'name' (see Apply)
	LdrObject const* LdrObject::Child(char const* name) const
	{
		LdrObject const* obj = nullptr;
		Apply([&](LdrObject const* o) { obj = o; return false; }, name);
		return obj;
	}
	LdrObject* LdrObject::Child(char const* name)
	{
		return const_call(Child(name));
	}

	// Get a child object of this object by index
	LdrObject const* LdrObject::Child(int index) const
	{
		if (index < 0 || index >= isize(m_child)) throw std::runtime_error(std::format("LdrObject child index ({}) out of range [0,{})", index, isize(m_child)));
		return m_child[index].get();
	}
	LdrObject* LdrObject::Child(int index)
	{
		return const_call(Child(index));
	}

	// Get/Set the object to world transform of this object or the first child object matching 'name' (see Apply)
	m4x4 LdrObject::O2W(char const* name) const
	{
		auto obj = Child(name);
		if (obj == nullptr)
			return m4x4::Identity();

		// Combine parent transforms back to the root
		auto o2w = obj->m_o2p;
		for (auto p = obj->m_parent; p != nullptr; p = p->m_parent)
		{
			o2w = p->m_o2p * o2w;
		}

		return o2w;
	}
	void LdrObject::O2W(m4x4 const& o2w, char const* name)
	{
		Apply([&](LdrObject* o)
		{
			o->m_o2p = o->m_parent ? InvertOrthonormal(o->m_parent->O2W()) * o2w : o2w;
			assert(FEql(o->m_o2p.w.w, 1.0f) && "Invalid instance transform");
			return true;
		}, name);
	}

	// Get/Set the object to parent transform of this object or child objects matching 'name' (see Apply)
	m4x4 LdrObject::O2P(char const* name) const
	{
		auto obj = Child(name);
		return obj ? obj->m_o2p : m4x4::Identity();
	}
	void LdrObject::O2P(m4x4 const& o2p, char const* name)
	{
		assert(FEql(o2p.w.w, 1.0f) && "Invalid instance transform");
		assert(IsFinite(o2p) && "Invalid instance transform");
		Apply([&](LdrObject* o)
		{
			o->m_o2p = o2p;
			return true;
		}, name);
	}

	// Get/Set the animation time of this object or child objects matching 'name' (see Apply)
	double LdrObject::AnimTime(char const* name) const
	{
		auto obj = Child(name);
		return obj ? obj->m_anim_time_s : 0.0;
	}
	void LdrObject::AnimTime(double time_s, char const* name)
	{
		Apply([&](LdrObject* o)
		{
			// Set the time for the root animation and flipbook
			o->m_anim_time_s = time_s;

			// Set the time for any skinned model animation
			if (o->m_pose)
				o->m_pose->AnimTime(time_s);

			return true;
		}, name);
	}

	// Get/Set the visibility of this object or child objects matching 'name' (see Apply)
	bool LdrObject::Visible(char const* name) const
	{
		auto obj = Child(name);
		return obj ? !AllSet(obj->Flags(), ELdrFlags::Hidden) : false;
	}
	void LdrObject::Visible(bool visible, char const* name)
	{
		Flags(ELdrFlags::Hidden, !visible, name);
	}

	// Get/Set the render mode for this object or child objects matching 'name' (see Apply)
	bool LdrObject::Wireframe(char const* name) const
	{
		auto obj = Child(name);
		return obj ? AllSet(obj->Flags(), ELdrFlags::Wireframe) : false;
	}
	void LdrObject::Wireframe(bool wireframe, char const* name)
	{
		Flags(ELdrFlags::Wireframe, wireframe, name);
	}

	// Get/Set the visibility of normals for this object or child objects matching 'name' (see Apply)
	bool LdrObject::Normals(char const* name) const
	{
		auto obj = Child(name);
		return obj ? AllSet(obj->Flags(), ELdrFlags::Normals) : false;
	}
	void LdrObject::Normals(bool show, char const* name)
	{
		Flags(ELdrFlags::Normals, show, name);
	}

	// Get/Set screen space rendering mode for this object and all child objects
	bool LdrObject::ScreenSpace() const
	{
		auto obj = Child("");
		return obj ? static_cast<bool>(obj->m_screen_space) : false;
	}
	void LdrObject::ScreenSpace(bool screen_space)
	{
		Apply([=](LdrObject* o)
		{
			if (screen_space)
			{
				static constexpr int ViewPortSize = 2;

				// Do not include in scene bounds calculations because we're scaling
				// this model at a point that the bounding box calculation can't see.
				o->Flags(ELdrFlags::SceneBoundsExclude, true);

				// Update the rendering 'i2w' transform on add-to-scene.
				o->m_screen_space = o->OnAddToScene += [](LdrObject& ob, Scene const& scene)
				{
					// The 'ob.m_i2w' is a normalised screen space position
					// (-1,-1,-0) is the lower left corner on the near plane,
					// (+1,+1,-1) is the upper right corner on the far plane.
					auto w = float(scene.m_viewport.Width);
					auto h = float(scene.m_viewport.Height);
					auto c2w = scene.m_cam.CameraToWorld();

					// Screen space uses a normalised orthographic projection, with reversed depth to match the main camera.
					// The scene's screen space shift is applied after the projection, so that stereo views see the object at a depth.
					ob.m_c2s = m4x4::Translation(scene.m_screen_space_shift, 0, 0) * (w >= h
						? m4x4::ProjectionOrthographic(float(ViewPortSize) * w / h, float(ViewPortSize), 1.01f, -0.01f, true)
						: m4x4::ProjectionOrthographic(float(ViewPortSize), float(ViewPortSize) * h / w, 1.01f, -0.01f, true));

					// Scale the object to normalised screen space
					auto scale = w >= h
						? m4x4::Scale(0.5f * ViewPortSize * (w / h), 0.5f * ViewPortSize, 1, v4::Origin())
						: m4x4::Scale(0.5f * ViewPortSize, 0.5f * ViewPortSize * (h / w), 1, v4::Origin());

					// Scale the X,Y position so that positions are still in normalised screen space
					ob.m_i2w.pos.x *= w >= h ? (w / h) : 1.0f;
					ob.m_i2w.pos.y *= w >= h ? 1.0f : (h / w);

					// Convert 'i2w', which is being interpreted as 'i2c', into an actual 'i2w'
					ob.m_i2w = c2w * ob.m_i2w * scale;
				};
			}
			else
			{
				o->m_c2s = m4x4::Zero();
				o->Flags(ELdrFlags::SceneBoundsExclude, false);
				o->OnAddToScene -= o->m_screen_space;
			}
			return true;
		}, "");
	}

	// Get/Set meta behaviour flags for this object or child objects matching 'name' (see Apply)
	ELdrFlags LdrObject::Flags(char const* name) const
	{
		// Mainly used to allow non-user objects to be added to a scene
		// and not affect the bounding box of the scene
		auto obj = Child(name);
		return obj ? obj->m_flags_local : ELdrFlags::None;
	}
	void LdrObject::Flags(ELdrFlags flags, bool state, char const* name)
	{
		Apply([=](LdrObject* o)
		{
			// Apply flag changes
			auto previous_flags = o->m_flags_local;
			o->m_flags_local = SetBits(o->m_flags_local, flags, state);

			// Hidden
			if (o->m_model != nullptr)
			{
				// Ldraw doesn't add instances that are hidden. Don't set the nugget's
				// hidden flag, because hidden Ldraw objects may still be instanced.
			}

			// Wireframe
			if (AllSet(o->Flags(), ELdrFlags::Wireframe))
			{
				o->m_pso.Set<EPipeState::FillMode>(D3D12_FILL_MODE_WIREFRAME);
			}
			else
			{
				o->m_pso.Clear<EPipeState::FillMode>();
			}

			// No Z Test
			if (AllSet(o->Flags(), ELdrFlags::NoZTest))
			{
				// Don't test against Z.
				o->m_pso.Set<EPipeState::DepthEnable>(FALSE);
			}
			else
			{
				o->m_pso.Clear<EPipeState::DepthEnable>();
			}

			// If NoZWrite
			if (AllSet(o->Flags(), ELdrFlags::NoZWrite))
			{
				// Don't write to Z.
				o->m_pso.Set<EPipeState::DepthWriteMask>(D3D12_DEPTH_WRITE_MASK_ZERO);
			}
			else
			{
				o->m_pso.Clear<EPipeState::DepthWriteMask>();
			}

			// Only depth-policy changes own automatic draw ordering; unrelated flags must preserve explicit groups.
			if (AnySet(previous_flags ^ o->m_flags_local, ELdrFlags::NoZTest | ELdrFlags::NoZWrite))
			{
				if (AllSet(o->m_flags_local, ELdrFlags::NoZTest))
					o->m_sko.Group(ESortGroup::PostAlpha);
				else if (AllSet(o->m_flags_local, ELdrFlags::NoZWrite))
					o->m_sko.Group(ESortGroup::PreOpaques);
				else
					o->m_sko.ClearGroup();
			}

			// Normals
			if (o->m_model != nullptr)
			{
				auto show_normals = AllSet(o->Flags(), ELdrFlags::Normals);
				ShowNormals(o->m_model.get(), show_normals);
			}

			// Shadow cast
			{
				auto vampire = AllSet(o->Flags(), ELdrFlags::ShadowCastExclude);
				o->m_iflags = SetBits(o->m_iflags, EInstFlag::ShadowCastExclude, vampire);
			}

			// Environment map capture
			{
				auto envmap_exclude = AllSet(o->Flags(), ELdrFlags::EnvMapCaptureExclude);
				o->m_iflags = SetBits(o->m_iflags, EInstFlag::EnvMapCaptureExclude, envmap_exclude);
			}

			// Non-Affine
			{
				auto non_affine = AllSet(o->Flags(), ELdrFlags::NonAffine);
				o->m_iflags = SetBits(o->m_iflags, EInstFlag::NonAffine, non_affine);
			}

			// Animated
			if (AllSet(o->Flags(), ELdrFlags::Animated))
			{
				InvalidateRecursiveFlags();
			}
			return true;
		}, name);
	}

	// Flags that propagate to the parent (i.e., if the child has it, then I have it)
	ELdrFlags LdrObject::RecursiveFlags() const
	{
		// Lazy update recursive flags
		if (AllSet(m_flags_recursive, ELdrFlags::Invalidated))
		{
			// Read flags from children
			m_flags_recursive = ELdrFlags::None;
			for (auto const& child : m_child)
				m_flags_recursive = SetBits(m_flags_recursive, child->RecursiveFlags(), true);

			// Apply flags that propagate to the parent
			if (AllSet(Flags(), ELdrFlags::Animated))
			{
				m_flags_recursive = SetBits(m_flags_recursive, ELdrFlags::Animated, true);
			}
		}
		return m_flags_recursive;
	}
	void LdrObject::InvalidateRecursiveFlags()
	{
		// Invalidate all parent recursive flags
		for (auto p = this; p != nullptr; p = p->m_parent)
			p->m_flags_recursive = SetBits(p->m_flags_recursive, ELdrFlags::Invalidated, true);
	}

	// Get/Set the render group for this object or child objects matching 'name' (see Apply)
	ESortGroup LdrObject::SortGroup(char const* name) const
	{
		auto obj = Child(name);
		return obj ? obj->m_sko.Group() : ESortGroup::Default;
	}
	void LdrObject::SortGroup(ESortGroup grp, char const* name)
	{
		Apply([=](LdrObject* o)
		{
			o->m_sko.Group(grp);
			return true;
		}, name);
	}

	// Get/Set the nugget flags for this object or child objects matching 'name' (see Apply)
	ENuggetFlag LdrObject::NuggetFlags(char const* name, int index) const
	{
		auto obj = Child(name);
		if (obj == nullptr || obj->m_model == nullptr)
			return ENuggetFlag::None;

		auto nug = obj->m_model->m_nuggets;
		for (int i = 0; i != index && nug; ++i, nug = nug->m_next) {}
		return nug ? nug->m_nflags : throw std::runtime_error("nugget index out of range");
	}
	void LdrObject::NuggetFlags(ENuggetFlag flags, bool state, char const* name, int index)
	{
		Apply([=](LdrObject* obj)
		{
			// Note: this will apply to all instances of the model
			if (obj->m_model != nullptr)
			{
				auto nug = obj->m_model->m_nuggets;
				for (int i = 0; i != index && nug; ++i, nug = nug->m_next) {}
				if (nug == nullptr)
					throw std::runtime_error("nugget index out of range");

				nug->flags(flags, state);
			}
			return true;
		}, name);
	}

	// Get/Set the nugget flags for this object or child objects matching 'name' (see Apply)
	Colour32 LdrObject::NuggetTint(char const* name, int index) const
	{
		auto obj = Child(name);
		if (obj == nullptr || obj->m_model == nullptr)
			return Colour32White;

		auto nug = obj->m_model->m_nuggets;
		for (int i = 0; i != index && nug; ++i, nug = nug->m_next) {}
		return nug
			? nug->mat().ComponentOrDefault<materials::BaseColour>().m_colour
			: throw std::runtime_error("nugget index out of range");
	}
	void LdrObject::NuggetTint(Colour32 tint, char const* name, int index)
	{
		Apply([=](LdrObject* obj)
		{
			// Note: this will apply to all instances of the model
			if (obj->m_model != nullptr)
			{
				auto nug = obj->m_model->m_nuggets;
				for (int i = 0; i != index && nug; ++i, nug = nug->m_next) {}
				if (nug == nullptr)
					throw std::runtime_error("nugget index out of range");

				// Update the material
				auto mat = nug->mat().Clone();
				if (auto* bc = mat->Component<materials::BaseColour>())
				{
					bc->m_colour = tint;
					nug->mat(mat);
				}

				// Update the alpha variant nugget
				if (nug->RequiresAlpha())
				{
					ResourceFactory factory(obj->m_model->rdr());
					nug->AlphaVariant(factory, true);
				}
			}
			return true;
		}, name);
	}

	namespace
	{
		// Return a new PBR material to replace 'mat'. An existing PBR material is copied. Any other material is promoted, keeping its base colour,
		// roughness, two-sided state, and supported shader overlays. 'requires_alpha' selects blending for the promoted material.
		// Throws if an overlay cannot run with PBR passes.
		RefPtr<MaterialPBR> EditablePbrMaterial(Material const& mat, bool requires_alpha)
		{
			// Copy an existing PBR material so that all of its channels are preserved.
			if (auto const* current = dynamic_cast<MaterialPBR const*>(&mat); current != nullptr)
				return RefPtr<MaterialPBR>(::pr::compute::New<MaterialPBR>(*current), true);

			// Copy the common surface components from the ordinary material.
			auto material = RefPtr<MaterialPBR>(::pr::compute::New<MaterialPBR>(), true);
			if (auto const* base_colour = mat.Component<materials::BaseColour>(); base_colour != nullptr)
				material->m_base_colour = *base_colour;
			if (auto const* roughness = mat.Component<materials::Roughness>(); roughness != nullptr)
				material->m_roughness = *roughness;
			if (auto const* two_sided = mat.Component<materials::TwoSided>(); two_sided != nullptr)
				material->m_two_sided = *two_sided;

			// Keep the bounded procedural vertex stages supported by the stock PBR passes, and forward pixel families written for PBR.
			if (auto const* overlays = mat.Component<materials::ShaderOverlays>(); overlays != nullptr)
			{
				for (auto const& overlay : overlays->m_overlays)
				{
					auto const* procedural = dynamic_cast<ProceduralShader*>(overlay.m_overlay.get());
					if (procedural == nullptr)
						throw std::runtime_error("PBR material promotion does not support custom shader overlays");
					if (procedural->HasPixelFamily() && !procedural->HasPbrPixelFamily())
						throw std::runtime_error("PBR material promotion does not support simple-material procedural pixel shaders");
				}
				material->m_shaders = *overlays;
			}
			if (requires_alpha)
				material->m_alpha.m_mode = materials::EAlphaMode::Blend;

			return material;
		}
		RefPtr<MaterialPBR> EditablePbrMaterial(Nugget const& nug)
		{
			// A nugget's blending also depends on its tint and vertex colours, not only its material.
			return EditablePbrMaterial(nug.mat(), nug.RequiresAlpha());
		}
	}

	// Return the procedural surface assigned to a model nugget.
	std::optional<materials::ProceduralSurface> LdrObject::NuggetProceduralSurface(char const* name, int index) const
	{
		// Resolve the same named child and model-owned nugget contract as the other nugget accessors.
		auto obj = Child(name);
		if (obj == nullptr || obj->m_model == nullptr)
			return {};

		auto nug = obj->m_model->m_nuggets;
		for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
		{}
		if (nug == nullptr)
			throw std::runtime_error("nugget index out of range");

		auto const* surface = nug->mat().Component<materials::ProceduralSurface>();
		return surface != nullptr ? std::optional<materials::ProceduralSurface>(*surface) : std::nullopt;
	}

	// Set or clear the procedural surface assigned to a model nugget.
	void LdrObject::NuggetProceduralSurface(materials::ProceduralSurface const* surface, char const* name, int index)
	{
		// Apply model-owned material replacement consistently with existing nugget editing APIs.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the existing nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			auto nug = obj->m_model->m_nuggets;
			for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
			{}
			if (nug == nullptr)
				throw std::runtime_error("nugget index out of range");

			auto material = EditablePbrMaterial(*nug.get());
			if (surface != nullptr)
				material->procedural_surface(*surface);
			else
				material->procedural_surface_clear();

			nug->mat(static_cast<MaterialPtr>(material));
			return true;
		}, name);
	}

	// Set or clear the normal map of a model nugget, promoting the nugget to a PBR material if needed.
	void LdrObject::NuggetNormalMap(Texture2D* tex, Sampler* sam, materials::ENormalMapSpace space, float scale, char const* name, int index)
	{
		// Apply model-owned material replacement consistently with existing nugget editing APIs.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the existing nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			auto nug = obj->m_model->m_nuggets;
			for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
			{}
			if (nug == nullptr)
				throw std::runtime_error("nugget index out of range");

			// A null texture leaves an empty slot, which the PBR passes treat as having no normal map.
			auto material = EditablePbrMaterial(*nug.get());
			auto slot = materials::TextureSlot{ Texture2DPtr(tex, true), SamplerPtr(sam, true), {}, materials::ETextureColourSpace::Linear, {} };
			material->normal_texture(slot, scale, space);

			nug->mat(static_cast<MaterialPtr>(material));
			return true;
		}, name);
	}

	// Set or clear the tint mask of a model nugget, promoting the nugget to a PBR material if needed.
	void LdrObject::NuggetTintMask(Texture2D* tex, Sampler* sam, char const* name, int index)
	{
		// Apply model-owned material replacement consistently with existing nugget editing APIs.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the existing nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			auto nug = obj->m_model->m_nuggets;
			for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
			{}
			if (nug == nullptr)
				throw std::runtime_error("nugget index out of range");

			// A null texture leaves an empty slot, which the PBR passes treat as having no tint mask.
			auto material = EditablePbrMaterial(*nug.get());
			auto slot = materials::TextureSlot{ Texture2DPtr(tex, true), SamplerPtr(sam, true), {}, materials::ETextureColourSpace::Linear, {} };
			material->tint_mask_texture(slot);

			nug->mat(static_cast<MaterialPtr>(material));
			return true;
		}, name);
	}

	namespace
	{
		// Replace the instance material override of 'obj', which has a model, with an edited PBR copy. 'edit' changes the copy before it is assigned.
		// Without an existing override, the copy starts from nugget 'index's material.
		void EditMaterialOverride(LdrObject* obj, int index, std::function<void(MaterialPBR&)> const& edit)
		{
			// Edit a PBR copy of the existing override, or start from the selected nugget's material when there is no override yet.
			auto material = RefPtr<MaterialPBR>{};
			if (obj->m_material != nullptr)
			{
				material = EditablePbrMaterial(*obj->m_material.get(), obj->m_material->RequiresAlpha());
			}
			else
			{
				auto nug = obj->m_model->m_nuggets;
				for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
				{}
				if (nug == nullptr)
					throw std::runtime_error("nugget index out of range");

				material = EditablePbrMaterial(*nug.get());
			}
			edit(*material.get());
			obj->m_material = static_cast<MaterialPtr>(material);

			// An instance material that needs blending makes the renderer skip the opaque nuggets, so the shared model needs alpha variants to draw instead.
			if (obj->m_material->RequiresAlpha())
			{
				ResourceFactory factory(obj->m_model->rdr());
				for (auto& n : Enumerate(obj->m_model->m_nuggets))
				{
					if (!n.HasAlphaVariant())
						n.AlphaVariant(factory, true);
				}
			}
		}
	}

	// Set or clear the normal map of this object's instance material, leaving the shared model unchanged.
	void LdrObject::MaterialOverrideNormalMap(Texture2D* tex, Sampler* sam, materials::ENormalMapSpace space, float scale, char const* name, int index)
	{
		// Apply to each matched object's own material override, so other instances of the same model are not affected.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			EditMaterialOverride(obj, index, [=](MaterialPBR& material)
			{
				// A null texture leaves an empty slot, which the PBR passes treat as having no normal map.
				auto slot = materials::TextureSlot{ Texture2DPtr(tex, true), SamplerPtr(sam, true), {}, materials::ETextureColourSpace::Linear, {} };
				material.normal_texture(slot, scale, space);
			});
			return true;
		}, name);
	}

	// Replace the shader overlays of one render step in this object's instance material, leaving the shared model unchanged.
	void LdrObject::MaterialOverrideShader(ERenderStep step, Shader* shader, char const* name, int index)
	{
		// A procedural shader is valid only for its declared render step, and the override is a PBR material that draws the model's own vertices.
		if (auto const* procedural = dynamic_cast<ProceduralShader const*>(shader); procedural != nullptr)
		{
			if (procedural->m_rdr_step != step)
				throw std::invalid_argument("Procedural shader render-step contract does not match its material override binding");
			if (procedural->HasVertexShader())
				throw std::invalid_argument("Material override shaders cannot replace the vertex shader");
			if (procedural->HasPixelFamily() && !procedural->HasPbrPixelFamily())
				throw std::invalid_argument("Material override shaders must use the PBR forward pixel family");
		}

		// Apply to each matched object's own material override, so other instances of the same model are not affected.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			// Replacing a whole step's overlays would discard the shader that generates a procedural model's vertices.
			switch (obj->m_model->m_vertex_source)
			{
				case EVertexSource::Buffer: break;
				case EVertexSource::ProceduralVertexId:
					throw std::invalid_argument("Material override shaders do not support ProceduralVertexId models");
				default:
					throw std::invalid_argument("Unsupported material override vertex source");
			}

			EditMaterialOverride(obj, index, [=](MaterialPBR& material)
			{
				// Remove the step's existing overlays so the new shader is the only one, then add it unless the step is being cleared.
				auto& overlays = material.m_shaders.m_overlays;
				overlays.erase(std::remove_if(overlays.begin(), overlays.end(), [=](auto const& overlay) { return overlay.m_rdr_step == step; }), overlays.end());
				if (shader != nullptr)
					material.m_shaders.add(step, ShaderPtr(shader, true));
			});
			return true;
		}, name);
	}

	// Set the detail-normal slope map of a simple-material model nugget, or remove detail normals when 'tex' is null.
	void LdrObject::NuggetDetailNormals(Texture2D* tex, Sampler* sam, char const* name, int index)
	{
		// Apply model-owned material replacement consistently with existing nugget editing APIs.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the existing nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			auto nug = obj->m_model->m_nuggets;
			for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
			{}
			if (nug == nullptr)
				throw std::runtime_error("nugget index out of range");

			// Detail normals are a simple-material feature; copying keeps the shared layer set of an existing component.
			auto const* current = dynamic_cast<MaterialSimple const*>(&nug->mat());
			if (current == nullptr)
				throw std::runtime_error("Detail normals require a simple material");

			auto material = RefPtr<MaterialSimple>(::pr::compute::New<MaterialSimple>(*current), true);
			if (tex != nullptr)
				material->detail_normals(Texture2DPtr(tex, true), SamplerPtr(sam, true));
			else
				material->detail_normals_clear();

			nug->mat(static_cast<MaterialPtr>(material));
			return true;
		}, name);
	}

	// Set the GPU-written draw arguments of a model nugget and its dependents, or remove them when 'buffer' is null.
	void LdrObject::NuggetDrawArgs(ID3D12Resource* buffer, int64_t offset, ID3D12Resource* bounds, int capacity, char const* name, int index)
	{
		// Apply to the model nugget, as the other nugget setters do.
		Apply([=](LdrObject* obj)
		{
			// Ignore matched objects without geometry, as the existing nugget setters do.
			if (obj->m_model == nullptr)
				return true;

			auto nug = obj->m_model->m_nuggets;
			for (auto i = 0; i != index && nug; ++i, nug = nug->m_next)
			{}
			if (nug == nullptr)
				throw std::runtime_error("nugget index out of range");

			// Dependent nuggets draw the same geometry in other steps, so they share the argument record.
			auto args = buffer != nullptr
				? rdr12::NuggetDrawArgs{ .m_buffer = D3DPtr<ID3D12Resource>(buffer, true), .m_offset = offset, .m_bounds = D3DPtr<ID3D12Resource>(bounds, true), .m_capacity = capacity }
				: rdr12::NuggetDrawArgs{};
			nug->Dependents([&](Nugget& n)
			{
				// Each nugget keeps its own buffer reference.
				n.m_draw_args = args;
			});
			return true;
		}, name);
	}

	// Colour assignment helpers
	namespace
	{
		// Walk the parents of 'obj' combining the group colours of each parent.
		Colour32 CalculateInstanceColour(LdrObject const* obj, Colour32 col)
		{
			for (auto p = obj; p != nullptr; p = p->m_parent)
				col = Clamp(col, Colour32Zero, p->m_group_tint);
			return col;
		}

		// Assigns 'new_colour' to 'obj' and ensures that the nugget has alpha variants if needed. Not recursive.
		void AssignColour(LdrObject* obj, Colour32 new_colour, bool base_colour)
		{
			// Update the base colour before applying parent group colours.
			if (base_colour)
				obj->m_base_colour = new_colour;

			// Update the instance colour
			obj->m_colour = CalculateInstanceColour(obj, new_colour);

			// Ensure the nuggets have alpha variants if needed.
			if (HasAlpha(obj->m_colour) && obj->m_model != nullptr && !obj->m_model->m_nuggets->HasAlphaVariant())
			{
				// This is a one-way operation because models/nuggets are shared by instances,
				// and we can't tell whether existing instances are still using alpha colours.
				ResourceFactory factory(obj->m_model->rdr());

				// Recreate the alpha variant of the nugget
				// Don't clear if alpha == false because other instances might still need them
				for (auto& nug : Enumerate(obj->m_model->m_nuggets))
					nug.AlphaVariant(factory, true);
			}
		}
	}

	// The group colour is a multiplier applied to the colour of all child objects.
	Colour32 LdrObject::GroupTint(char const* name) const
	{
		auto obj = Child(name);
		return obj ? obj->m_group_tint : Colour32White;
	}
	void LdrObject::GroupTint(Colour32 colour, char const* name)
	{
		Apply([=](LdrObject* o)
		{
			o->m_group_tint = colour;
			
			// Setting the group tint of a LdrGroup is the same as setting its base colour
			if (o->m_type == ELdrObject::Group)
				o->m_group_tint = colour;

			// If group colour is being applied recursively, then we don't need to recurse here
			// Just assign the colour, the outer Apply will visit all children
			if (name && *name == 0)
			{
				AssignColour(o, CalculateInstanceColour(o, o->m_base_colour), false);
			}
			// If not recurse, then we need to update the instance colour of this and all child objects
			else
			{
				// Update the instance colour of this and all child objects
				o->Apply([](LdrObject* oo)
				{
					AssignColour(oo, CalculateInstanceColour(oo, oo->m_base_colour), false);
					return true;
				}, "");
			}
			return true;
		}, name);
	}

	// Get/Set the colour of this object or child objects matching 'name' (see Apply)
	// If 'base_colour' is true, then the object's colour is changed to the given value. If false, then the colour is combined with the base colour as a tint using 'op'
	Colour32 LdrObject::Colour(bool base_colour, char const* name) const
	{
		Colour32 col;
		Apply([&](LdrObject const* o)
		{
			col = base_colour ? o->m_base_colour : o->m_colour;
			return false; // stop at the first match
		}, name);
		return col;
	}
	void LdrObject::Colour(bool base_colour, Colour32 colour, char const* name, EColourOp op, float op_value)
	{
		Apply([=](LdrObject* o)
		{
			// Calculate the new colour based on the operation
			auto base = o->m_base_colour;
			switch (op)
			{
				case EColourOp::Overwrite:
					base = colour;
					break;
				case EColourOp::Add:
					base = o->m_base_colour + colour;
					break;
				case EColourOp::Subtract:
					base = o->m_base_colour - colour;
					break;
				case EColourOp::Multiply:
					base = o->m_base_colour * colour;
					break;
				case EColourOp::Lerp:
					base = Lerp(o->m_base_colour, colour, op_value);
					break;
				default:
					throw std::runtime_error("Invalid colour operation");
			}

			// Assign the colour
			AssignColour(o, base, base_colour);

			// We don't need to worry about recursion because instance colour is based
			// on group colour so settings the colour does not effect child objects.
			return true;
		}, name);

		// Setting the colour of a LdrGroup is the same as setting the group tint
		if (m_type == ELdrObject::Group && name == nullptr)
			GroupTint(m_colour, nullptr);
	}

	// Restore the colour to the initial colour for this object or child objects matching 'name' (see Apply)
	void LdrObject::ResetColour(char const* name)
	{
		Colour(false, m_base_colour, name, EColourOp::Overwrite);
	}

	// Return the selected packed target and blend weight.
	Colour32 LdrObject::ColourBlend(char const* name) const
	{
		// A missing selection has the same disabled, black default as a new object.
		auto obj = Child(name);
		return obj ? obj->m_colour_blend : Colour32{};
	}

	// Set the instance-owned RGB override without changing shared geometry, materials, or alpha classification.
	void LdrObject::ColourBlend(Colour32 blend, char const* name)
	{
		// All packed values are valid: RGB stores the target and alpha stores the blend weight.
		Apply([&](LdrObject* obj)
		{
			// Each selected instance owns its override, even when models are shared.
			obj->m_colour_blend = blend;
			return true;
		}, name);
	}

	// Return the dither word of the selected object, or zero if absent.
	uint32_t LdrObject::Dither(char const* name) const
	{
		// A missing selection reports the default, which draws every pixel.
		auto obj = Child(name);
		return obj ? obj->m_dither : 0U;
	}

	// Set the instance-owned dither word. Every value is valid; see 'pr/view3d-12/shaders/population.hlsli' for the layout.
	void LdrObject::Dither(uint32_t dither, char const* name)
	{
		// Each selected instance owns its dither, even when models are shared.
		Apply([&](LdrObject* obj)
		{
			// Store the word for the next element upload.
			obj->m_dither = dither;
			return true;
		}, name);
	}

	// Return the emissive scale of the first selected object.
	float LdrObject::EmissiveScale(char const* name) const
	{
		// A missing selection reports the neutral scale of a new object.
		auto obj = Child(name);
		return obj ? obj->m_emissive : 1.0f;
	}

	// Set the instance-owned multiplier of material emissive colour without changing shared models or materials.
	void LdrObject::EmissiveScale(float scale, char const* name)
	{
		// Each selected instance owns its scale, even when models are shared.
		Apply([&](LdrObject* obj)
		{
			// Store the scale on the instance so it reaches the shader constants of every nugget drawn for it.
			obj->m_emissive = scale;
			return true;
		}, name);
	}

	// Return the soft depth of the first selected object.
	float LdrObject::SoftDepth(char const* name) const
	{
		// A missing selection reports the hard intersections of a new object.
		auto obj = Child(name);
		return obj ? obj->m_soft_depth : 0.0f;
	}

	// Set the instance-owned depth over which transparent fragments fade out in front of the opaque scene.
	void LdrObject::SoftDepth(float depth, char const* name)
	{
		// The fade divides by the depth, so a negative depth is a caller error rather than a disabled fade.
		assert(depth >= 0.0f);

		// Each selected instance owns its depth, even when models are shared.
		Apply([&](LdrObject* obj)
		{
			// Store the depth on the instance so it reaches the shader constants of every nugget drawn for it.
			obj->m_soft_depth = depth;
			return true;
		}, name);
	}

	// Return the additive fraction of the first selected object.
	float LdrObject::AdditiveFraction(char const* name) const
	{
		// A missing selection reports the normal blend of a new object.
		auto obj = Child(name);
		return obj ? obj->m_additive : 0.0f;
	}

	// Set the instance-owned fraction of weighted transparent light that adds to the scene rather than blending over it.
	void LdrObject::AdditiveFraction(float fraction, char const* name)
	{
		// The fraction splits a fragment's alpha between blending and adding, so values outside [0,1] are caller errors.
		assert(fraction >= 0.0f && fraction <= 1.0f);

		// Each selected instance owns its fraction, even when models are shared.
		Apply([&](LdrObject* obj)
		{
			// Store the fraction on the instance so it reaches the shader constants of every nugget drawn for it.
			obj->m_additive = fraction;
			return true;
		}, name);
	}

	// Return the shadow model of the first selected object.
	ModelPtr LdrObject::ShadowModel(char const* name) const
	{
		// A missing selection reports the own-model shadow of a new object.
		auto obj = Child(name);
		return obj ? obj->m_shadow_model : nullptr;
	}

	// Set the model that the selected objects draw into shadow maps in place of their own model.
	void LdrObject::ShadowModel(ModelPtr model, char const* name)
	{
		// Each selected instance holds its own reference, even when models are shared.
		Apply([&](LdrObject* obj)
		{
			// The shadow map step reads this when the object is added to a scene.
			obj->m_shadow_model = model;
			return true;
		}, name);
	}

	// Get/Set the reflectivity of this object or child objects matching 'name' (see Apply)
	float LdrObject::Reflectivity(char const* name) const
	{
		float env;
		Apply([&](LdrObject const* o)
		{
			env = o->m_env;
			return false; // stop at the first match
		}, name);
		return env;
	}
	void LdrObject::Reflectivity(float reflectivity, char const* name)
	{
		Apply([=](LdrObject* o)
		{
			o->m_env = reflectivity;
			return true;
		}, name);
	}

	// Set the texture on this object or child objects matching 'name' (see Apply).
	// Note for 'difference-mode' drawlist management: if the object is currently in one or more drawlists
	// (i.e. added to a scene) it will need to be removed and re-added so that the sort order is correct.
	void LdrObject::SetTexture(Texture2D* tex, char const* name)
	{
		Apply([=](LdrObject* o)
		{
			if (o->m_model == nullptr)
				return true;

			Texture2DPtr ptex(tex, true);
			ResourceFactory factory(o->m_model->rdr());
			for (auto& nug : Enumerate(o->m_model->m_nuggets))
			{
				// Update the material
				auto mat = nug.mat().Clone();
				if (auto* bc = mat->Component<materials::BaseColour>())
				{
					bc->m_tex.m_texture = ptex;
					nug.mat(mat);
				}

				// Recreate the alpha variant of the nugget
				if (nug.RequiresAlpha())
					nug.AlphaVariant(factory, true);
			}

			return true;
		}, name);
	}

	// Set the sampler on the nuggets of this object or child objects matching 'name' (see Apply).
	// Note for 'difference-mode' drawlist management: if the object is currently in one or more drawlists
	// (i.e. added to a scene) it will need to be removed and re-added so that the sort order is correct.
	void LdrObject::SetSampler(Sampler* sam, char const* name)
	{
		Apply([=](LdrObject* o)
		{
			if (o->m_model == nullptr) return true;
			for (auto& nug : Enumerate(o->m_model->m_nuggets))
			{
				// Update the material
				auto mat = nug.mat().Clone();
				if (auto* bc = mat->Component<materials::BaseColour>())
				{
					bc->m_tex.m_sampler = SamplerPtr(sam, true);
					nug.mat(mat);
				}
			}

			return true;
		}, name);
	}

	// Return the bounding box for this object in model space
	// To convert this to parent space multiply by 'm_o2p'
	// e.g. BBoxMS() for "*Box { 1 2 3 *o2w{*rand} }" will return bb.m_centre = origin, bb.m_radius = (1,2,3)
	BBox LdrObject::BBoxMS(EBBoxFlags bbox_flags, std::function<bool(LdrObject const&)> pred, m4x4 const* o2base_, ELdrFlags parent_flags) const
	{
		// 'm_root_anim' is an instance-space offset, so doesn't apply to the model-space bbox
		auto o2base = o2base_ ? *o2base_ : m4x4::Identity();

		// Combine recursive flags
		auto ldr_flags = Flags() | (parent_flags & (ELdrFlags::BBoxExclude | ELdrFlags::NonAffine));

		// Start with the bbox for this object
		auto obj_bbox = BBox::Reset();
		if (m_model != nullptr && !AnySet(ldr_flags, ELdrFlags::BBoxExclude) && pred(*this)) // Get the bbox from the graphics model
		{
			auto bbox = BBox::Reset();

			// If the model is skinned, then we need the cached current-pose object/root-space bbox.
			auto skinned_bbox = m_pose && m_model->m_skin
				? m_model->rdr().SkinnedModelBBox(*m_model.get(), *m_pose.get())
				: std::optional<BBox>{};

			// Transform the bbox into LdrObject-local space.
			if (skinned_bbox)
			{
				bbox = IsAffine(o2base) ? (o2base * *skinned_bbox) : MulNonAffine(o2base, *skinned_bbox);
			}

			// Fallback to the static bbox if the model
			else if (m_model->m_bbox.valid())
			{
				auto m2base = o2base;
				if (m_pose) m2base *= m_pose->RootToAnim();
				m2base *= m_model->m_m2root;

				bbox = IsAffine(m2base) ? (m2base * m_model->m_bbox) : MulNonAffine(m2base, m_model->m_bbox);
			}

			Grow(obj_bbox, bbox);
		}

		// Add the bounding boxes of the children
		if (AllSet(bbox_flags, EBBoxFlags::IncludeChildren))
		{
			for (auto& child : m_child)
			{
				// 'base' is the LdrObject within the hierarchy that the bbox is being calculated relative to.
				auto c2base = o2base * child->m_o2p;
				if (child->m_root_anim)
					c2base *= child->m_root_anim.RootToAnim(child->m_anim_time_s);

				// Calculate the child bbox in 'base' model space
				auto cbbox = child->BBoxMS(bbox_flags, pred, &c2base, ldr_flags);
				if (cbbox.valid())
					Grow(obj_bbox, cbbox);
			}
		}
		return obj_bbox;
	}
	BBox LdrObject::BBoxMS(EBBoxFlags flags) const
	{
		return BBoxMS(flags, [](LdrObject const&) { return true; });
	}

	// Return the bounding box for this object in world space.
	// If this is a top level object, this will be equivalent to 'm_o2p * BBoxMS()'
	// If not then, then the returned bbox will be transformed to the top level object space
	BBox LdrObject::BBoxWS(EBBoxFlags flags, std::function<bool(LdrObject const&)> pred) const
	{
		// Get the model-space bbox
		auto bbox = BBoxMS(flags, pred);
		if (bbox.valid())
		{
			// Transform it into world space
			for (LdrObject const* p = this; p; p = p->m_parent)
			{
				auto o2p = p->m_o2p;
				if (p->m_root_anim) o2p *= p->m_root_anim.RootToAnim(p->m_anim_time_s);
				bbox = IsAffine(o2p) ? (o2p * bbox) : MulNonAffine(o2p, bbox);
			}
		}
		return bbox;
	}
	BBox LdrObject::BBoxWS(EBBoxFlags flags) const
	{
		return BBoxWS(flags, [](LdrObject const&) { return true; });
	}

	// Add/Remove 'child' as a child of this object
	void LdrObject::AddChild(LdrObjectPtr& child)
	{
		PR_ASSERT(PR_DBG, child->m_parent != this, "child is already a child of this object");
		PR_ASSERT(PR_DBG, child->m_parent == nullptr, "child already has a parent");
		child->m_parent = this;
		m_child.push_back(child);
	}
	LdrObjectPtr LdrObject::RemoveChild(LdrObjectPtr& child)
	{
		PR_ASSERT(PR_DBG, child->m_parent == this, "child is not a child of this object");
		auto idx = index_of(m_child, child);
		return RemoveChild(idx);
	}
	LdrObjectPtr LdrObject::RemoveChild(size_t i)
	{
		PR_ASSERT(PR_DBG, i >= 0 && i < m_child.size(), "child index out of range");
		auto child = m_child[i];
		m_child.erase(std::begin(m_child) + i);
		child->m_parent = nullptr;
		return child;
	}
	void LdrObject::RemoveAllChildren()
	{
		while (!m_child.empty())
			RemoveChild(0);
	}

	// True if this object or any child objects are currently animating
	bool LdrObject::IsAnimating() const
	{
		if (!AllSet(RecursiveFlags(), ELdrFlags::Animated))
			return false;
		
		return Apply([](LdrObject const* obj)
		{
			if (obj->m_root_anim || obj->m_flipbook)
				return false; // stop, found an animating object

			if (obj->m_pose && obj->m_pose->IsAnimating())
				return false; // stop, found an animating object

			return true; // continue
		}, "") == false;
	}

	// Called when there are no more references to this object
	void LdrObject::RefCountZero(RefCount<LdrObject>* doomed)
	{
		delete static_cast<LdrObject*>(doomed);
	}
	long LdrObject::AddRef() const
	{
		return RefCount<LdrObject>::AddRef();
	}
	long LdrObject::Release() const
	{
		return RefCount<LdrObject>::Release();
	}
}
