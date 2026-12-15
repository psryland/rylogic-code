//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/instance/instance.h"
#include "pr/view3d-12/ldraw/ldraw.h"
#include "pr/view3d-12/model/nugget.h"
#include "pr/view3d-12/model/model.h"
#include "pr/view3d-12/model/animation.h"
#include "pr/view3d-12/model/animator.h"

namespace pr::rdr12::ldraw
{
	// An instance type for line drawer stock objects
	struct StockInstance
	{
		#define PR_RDR_INST(x)\
		x(m4x4     ,m_i2w   ,EInstComp::I2WTransform)\
		x(ModelPtr ,m_model ,EInstComp::ModelPtr    )
		PR_RDR12_INSTANCE_MEMBERS(StockInstance, PR_RDR_INST);
		#undef PR_RDR_INST
	};

	// An instance type for object bounding boxes
	struct BBoxInstance
	{
		#define PR_RDR_INST(x)\
		x(m4x4     ,m_i2w   ,EInstComp::I2WTransform   )\
		x(ModelPtr ,m_model ,EInstComp::ModelPtr       )
		PR_RDR12_INSTANCE_MEMBERS(BBoxInstance, PR_RDR_INST);
		#undef PR_RDR_INST
	};

	// The base instance type for LdrObjects
	struct RdrInstance
	{
		// Note: don't use 'm_i2w' to control the object transform, use m_o2p in the LdrObject instead
		#define PR_RDR_INST(x) \
		x(m4x4        ,m_i2w         ,EInstComp::I2WTransform      )/*     16 bytes, align 16 */\
		x(m4x4        ,m_c2s         ,EInstComp::C2SOptional       )/*     16 bytes, align 16 */\
		x(ModelPtr    ,m_model       ,EInstComp::ModelPtr          )/* 4 or 8 bytes, align 8 */\
		x(MaterialPtr ,m_material    ,EInstComp::MaterialPtr       )/* 4 or 8 bytes, align 8 */\
		x(PosePtr     ,m_pose        ,EInstComp::PosePtr           )/* 4 or 8 bytes, align 8 */\
		x(ModelPtr    ,m_shadow_model,EInstComp::ShadowModelPtr    )/* 4 or 8 bytes, align 8 */\
		x(PipeStates  ,m_pso         ,EInstComp::PipeStates        )/*    104 bytes, align 8 */\
		x(Colour32    ,m_colour      ,EInstComp::TintColour32      )/*      4 bytes, align 4 */\
		x(Colour32    ,m_colour_blend,EInstComp::ColourBlend32     )/*      4 bytes, align 4 */\
		x(uint32_t    ,m_dither      ,EInstComp::DitherWord        )/*      4 bytes, align 4 */\
		x(float       ,m_env         ,EInstComp::EnvMapReflectivity)/*      4 bytes, align 4 */\
		x(float       ,m_emissive    ,EInstComp::EmissiveScale     )/*      4 bytes, align 4 */\
		x(float       ,m_soft_depth  ,EInstComp::SoftDepth         )/*      4 bytes, align 4 */\
		x(float       ,m_additive    ,EInstComp::AdditiveFraction  )/*      4 bytes, align 4 */\
		x(EInstFlag   ,m_iflags      ,EInstComp::Flags             )/*      4 bytes, align 4 */\
		x(SKOverride  ,m_sko         ,EInstComp::SortkeyOverride   )/*      8 bytes, align 4 */
		PR_RDR12_INSTANCE_MEMBERS(RdrInstance , PR_RDR_INST);
		#undef PR_RDR_INST
	};
	
	// Root animation
	struct RootAnimation
	{
		// Notes:
		//  - This type is akin to the 'Pose' type.
		//    It's a runtime instance of the simple animation data. The animation time is owned by the LdrObject.

		RootAnimationPtr m_simple = {};

		// Returns the root relative to the origin (i.e., the root motion) at the given time
		m4x4 RootToAnim(double time_s) const
		{
			return m_simple ? m_simple->EvaluateAtTime(time_s) : m4x4::Identity();
		}

		// Has animation?
		explicit operator bool() const
		{
			return m_simple != nullptr;
		}
	};

	// Shows the direct children of an object one at a time, like the pages of a flipbook.
	// Child 'i' is the visible frame for animation times in [i / frame_rate, (i + 1) / frame_rate), with 'm_style' mapping
	// times outside [0, frame_count / frame_rate] back into that range. 'EAnimStyle::Continuous' is not a valid style.
	struct Flipbook
	{
		EAnimStyle m_style = EAnimStyle::Once;
		double m_frame_rate = 0.0; // Frames per second. Zero means "not a flipbook"

		// Return the index of the visible child at 'time_s' given 'frame_count' children. Returns -1 if there are no children.
		int FrameIndex(double time_s, int frame_count) const;

		// Return the animation time (in seconds) needed to show every one of 'frame_count' frames once. Returns zero for 'NoAnimation'.
		double Duration(int frame_count) const;

		// Is this object a flipbook?
		explicit operator bool() const
		{
			return m_frame_rate > 0.0;
		}
	};

	// An LDraw object
	struct LdrObject
		:RdrInstance
		,RefCounted<LdrObject>
	{
		// Notes:
		//  - Try not to use the RdrInstance members for things other than rendering
		//    they can temporarily have different models/transforms/etc during rendering of
		//    object bounding boxes etc.
		m4x4              m_o2p;             // Object to parent transform (or object to world if this is a top level object)
		ELdrObject        m_type;            // Object type
		LdrObject*        m_parent;          // The parent of this object, nullptr for top level instances.
		ObjectCont        m_child;           // A container of pointers to child instances
		string32          m_name;            // A name for the object
		GUID              m_context_id;      // The id of the context this instance was created in
		Colour32          m_base_colour;     // The original colour of this object
		Colour32          m_group_tint;      // A colour channel max applied recursively to all child objects
		RootAnimation     m_root_anim;       // Animation of the model root position
		Flipbook          m_flipbook;        // Shows one child at a time based on the animation time
		double            m_anim_time_s;     // The animation time of this object
		BBoxInstance      m_bbox_instance;   // Used for rendering the bounding box for this instance
		Sub               m_screen_space;    // True if this object should be rendered in screen space
		ELdrFlags         m_flags_local;     // Property flags controlling meta behaviour of this object only. DON'T USE DIRECTLY, use Flags()
		mutable ELdrFlags m_flags_recursive; // Recursive property flags of this object and all children. DON'T USE DIRECTLY, use RecursiveFlags()
		UserData          m_user_data;       // User data

		LdrObject(ELdrObject type, LdrObject* parent, Guid const& context_id);
		~LdrObject();

		// Return the type and name of this object
		string32 TypeAndName() const;

		// Return the full name (address) of this object
		string32 FullName() const;

		// Called just prior to this object being added to a scene.
		// Allows handlers to change the object's 'i2w' transform, visibility, etc., and to add their own instances to the scene.
		EventHandler<LdrObject&, Scene&, true> OnAddToScene;

		// Recursively add this object and its children to a scene
		void AddToScene(Scene& scene, m4x4 const& p2w = m4x4::Identity(), ELdrFlags parent_flags = ELdrFlags::None);

		// Recursively add the bounding box instance for this object using 'bbox_model'
		// located and scaled to the transform and box of this object
		void AddBBoxToScene(Scene& scene, m4x4 const& p2w = m4x4::Identity(), ELdrFlags parent_flags = ELdrFlags::None);

		// Apply an operation on this object or any of its child objects that match 'name'.
		// 'func' should have a signature: 'bool func(LdrObject* obj);' returning false to 'quick-out'.
		// 'name' == nullptr: apply to this object only,
		// 'name' == "": apply to this object and all children recursively.
		// 'name' == "foo": apply to all child objects named 'foo'.
		// 'name' == "#regex": apply to all child objects whose name matches the regex.
		// 'obj' is a recursion parameter, callers should use 'nullptr'
		// Returns 'true' if 'func' always returns 'true'.
		template <typename TFunc> bool Apply(TFunc func, char const* name = nullptr, LdrObject* obj = nullptr) const
		{
			if (obj == nullptr)
			{
				// The 'const-ness' of this function depends on 'func'
				obj = const_cast<LdrObject*>(this);
			}
			if (name == nullptr)
			{
				if (!func(obj))
					return false;
			}
			else if (name[0] == '\0')
			{
				if (!func(obj)) return false;
				for (auto& child : obj->m_child)
					if (!Apply(func, name, child.m_ptr))
						return false;
			}
			else
			{
				if ((name[0] == '#' && std::regex_match(obj->m_name.begin(), obj->m_name.end(), std::regex(&name[1]))) || obj->m_name == name)
				{
					if (!func(obj))
						return false;
				}
				for (auto& child : obj->m_child)
				{
					if (!Apply(func, name, child.m_ptr))
						return false;
				}
			}
			return true;
		}

		// Get the first child object of this object that matches 'name' (see Apply)
		LdrObject const* Child(char const* name) const;
		LdrObject* Child(char const* name);

		// Get a child object of this object by index
		LdrObject const* Child(int index) const;
		LdrObject* Child(int index);

		// Notes:
		//  - O2W,O2P are for unanimated object positions. This is because get/set should be symmetric.
		//  - To find the animated O2W/O2P at an animation time, access the 'm_root_anim' and 'm_pose' members.
		//    'm_root_anim' can be simply applied to the o2p transform, (see AddToScene() for reference).
		//    Use 'O2W() * m_root_anim.RootToAnim(m_anim_time_s) * m_pose->RootToAnim()' to find the animated root bone position.

		// Get/Set the object to world transform of this object or the first child object matching 'name' (see Apply)
		// Notes: It is more efficient to set O2P.
		m4x4 O2W(char const* name = nullptr) const;
		void O2W(m4x4 const& o2w, char const* name = nullptr);

		// Get/Set the object to parent transform of this object or child objects matching 'name' (see Apply)
		m4x4 O2P(char const* name = nullptr) const;
		void O2P(m4x4 const& o2p, char const* name = nullptr);

		// Get/Set the animation time of this object or child objects matching 'name' (see Apply)
		double AnimTime(char const* name = nullptr) const;
		void AnimTime(double time_s, char const* name = nullptr);

		// Get/Set the visibility of this object or child objects matching 'name' (see Apply)
		bool Visible(char const* name = nullptr) const;
		void Visible(bool visible, char const* name = nullptr);

		// Get/Set the render mode for this object or child objects matching 'name' (see Apply)
		bool Wireframe(char const* name = nullptr) const;
		void Wireframe(bool wireframe, char const* name = nullptr);

		// Get/Set the visibility of normals for this object or child objects matching 'name' (see Apply)
		bool Normals(char const* name = nullptr) const;
		void Normals(bool wireframe, char const* name = nullptr);

		// Get/Set screen space rendering mode for this object (and all child objects)
		bool ScreenSpace() const;
		void ScreenSpace(bool screen_space3);

		// Get/Set meta behaviour flags for this object or child objects matching 'name' (see Apply)
		ELdrFlags Flags(char const* name = nullptr) const;
		void Flags(ELdrFlags flags, bool state, char const* name = nullptr);

		// Flags that propagate to the parent (i.e., if the child has it, then I have it)
		ELdrFlags RecursiveFlags() const;
		void InvalidateRecursiveFlags();

		// Get/Set the render group for this object or child objects matching 'name' (see Apply)
		ESortGroup SortGroup(char const* name = nullptr) const;
		void SortGroup(ESortGroup grp, char const* name = nullptr);

		// Get/Set the nugget flags for this object or child objects matching 'name' (see Apply)
		ENuggetFlag NuggetFlags(char const* name, int index) const;
		void NuggetFlags(ENuggetFlag flags, bool state, char const* name, int index);

		// Get/Set the nugget tint colour for this object or child objects matching 'name' (see Apply)
		Colour32 NuggetTint(char const* name, int index) const;
		void NuggetTint(Colour32 tint, char const* name, int index);

		// Get, set, or clear the procedural surface component for a model nugget.
		std::optional<materials::ProceduralSurface> NuggetProceduralSurface(char const* name, int index) const;
		void NuggetProceduralSurface(materials::ProceduralSurface const* surface, char const* name, int index);

		// Set the normal map of a model nugget, or remove it when 'tex' is null. The nugget is promoted to a PBR material if needed.
		void NuggetNormalMap(Texture2D* tex, Sampler* sam, materials::ENormalMapSpace space, float scale, char const* name, int index);

		// Set the tint mask of a model nugget, or remove it when 'tex' is null. The nugget is promoted to a PBR material if needed.
		// The mask's R channel limits where the instance and population tint colours the base colour (see materials::TintMask).
		void NuggetTintMask(Texture2D* tex, Sampler* sam, char const* name, int index);

		// Set the detail-normal slope map of a simple-material model nugget, or remove detail normals when 'tex' is null.
		void NuggetDetailNormals(Texture2D* tex, Sampler* sam, char const* name, int index);

		// Set the GPU-written draw arguments of a model nugget and its dependents, or remove them when 'buffer' is null (see NuggetDrawArgs).
		void NuggetDrawArgs(ID3D12Resource* buffer, int64_t offset, ID3D12Resource* bounds, int capacity, char const* name, int index);

		// Set the normal map of this object's instance material override, or remove it when 'tex' is null. Only this object is changed;
		// the shared model and other instances of it keep their materials. When the object has no override yet, the override starts as a PBR
		// copy of nugget 'index's material. The override replaces the material of every nugget of the object's model.
		void MaterialOverrideNormalMap(Texture2D* tex, Sampler* sam, materials::ENormalMapSpace space, float scale, char const* name, int index);

		// Replace the shader overlays for 'step' in this object's instance material override with 'shader', or remove them when 'shader' is null.
		// The override starts as described for MaterialOverrideNormalMap. A procedural shader must be declared for 'step', must not replace the
		// vertex shader, and may only replace the PBR forward pixel family. ProceduralVertexId models are rejected before their material changes;
		// buffered models, including GPU-generated vertex buffers, are supported.
		void MaterialOverrideShader(ERenderStep step, Shader* shader, char const* name, int index);

		// Get/Set the group tint of this object or child objects matching 'name' (see Apply)
		Colour32 GroupTint(char const* name = nullptr) const;
		void GroupTint(Colour32 colour, char const* name = nullptr);

		// Get/Set the tint or base colour of this object or child objects matching 'name' (see Apply)
		// If 'base_colour' is true, then the object's colour is changed to the given value. If false, then the colour is combined with the base colour as a tint using 'op'
		Colour32 Colour(bool base_colour, char const* name = nullptr) const;
		void Colour(bool base_colour, Colour32 colour, char const* name = nullptr, EColourOp op = EColourOp::Overwrite, float op_value = 0.0f);

		// Restore the colour to the initial colour for this object or child objects matching 'name' (see Apply)
		void ResetColour(char const* name = nullptr);

		// Blend surface RGB towards the packed sRGB target using alpha/255 as a linear weight, without changing surface opacity.
		// Alpha zero disables the override. Name follows Apply; getters return the first match, or zero if absent.
		Colour32 ColourBlend(char const* name = nullptr) const;
		void ColourBlend(Colour32 blend, char const* name = nullptr);

		// Get/Set the screen-door dither word of this object or child objects matching 'name' (see Apply).
		// Zero draws every pixel. Build words with 'PopulationDitherWord' so that an object can cross-fade with a population instance.
		uint32_t Dither(char const* name = nullptr) const;
		void Dither(uint32_t dither, char const* name = nullptr);

		// Get/Set the instance-owned multiplier of material emissive colour for this object or child objects matching 'name' (see Apply).
		// One (the default) keeps the authored emission and zero turns it off. Shared models and materials are unchanged.
		float EmissiveScale(char const* name = nullptr) const;
		void EmissiveScale(float scale, char const* name = nullptr);

		// Get/Set the instance-owned soft depth of this object or child objects matching 'name' (see Apply). Transparent fragments fade out
		// linearly over this view depth in front of the opaque scene, so they do not show hard lines where they cut through it. Zero (the default)
		// keeps hard intersections. The depth is in world units and must not be negative.
		float SoftDepth(char const* name = nullptr) const;
		void SoftDepth(float depth, char const* name = nullptr);

		// Get/Set the instance-owned additive fraction of this object or child objects matching 'name' (see Apply). For weighted transparent
		// fragments, this fraction of the fragment's light (colour times alpha) adds to the scene behind it, and only the rest blends over it.
		// Overlapping additive fragments therefore brighten each other rather than average. Zero (the default) is a normal blend and one is purely
		// additive. Sorted transparency ignores it. 'fraction' must be in [0,1].
		float AdditiveFraction(char const* name = nullptr) const;
		void AdditiveFraction(float fraction, char const* name = nullptr);

		// Get/Set the model that this object or child objects matching 'name' (see Apply) draw into shadow maps in place of their own model. Null (the
		// default) casts the object's own model. A simpler model makes shadow drawing cheaper while the object keeps its detail on screen. A skinned
		// shadow model is posed by the object's pose, so it must use the same skeleton as the object's model. The getter returns the first match's
		// model, or null if absent. Remove the object from every scene before setting this, then re-add it. Scenes capture shadow geometry when the
		// object is added, and setting this may release the last reference to the previous shadow model, which must not be in any drawlist.
		ModelPtr ShadowModel(char const* name = nullptr) const;
		void ShadowModel(ModelPtr model, char const* name = nullptr);

		// Get/Set the reflectivity of this object or child objects matching 'name' (see Apply)
		float Reflectivity(char const* name = nullptr) const;
		void Reflectivity(float reflectivity, char const* name = nullptr);

		// Set the texture on this object or child objects matching 'name' (see Apply).
		// Note for difference mode drawlist management, if the object is currently in one or more drawlists
		// (i.e. added to a scene) it will need to be removed and re-added so that the sort order is correct.
		void SetTexture(Texture2D* tex, char const* name = nullptr);

		// Set the sampler on the nuggets of this object or child objects matching 'name' (see Apply).
		// Note for 'difference-mode' drawlist management: if the object is currently in one or more drawlists
		// (i.e. added to a scene) it will need to be removed and re-added so that the sort order is correct.
		void SetSampler(Sampler* sam, char const* name = nullptr);

		// Return the bounding box for this object in model space
		// To convert this to parent space multiply by 'm_o2p'
		// e.g. BBoxMS() for "*Box { 1 2 3 *o2w{*rand} }" will return bb.m_centre = origin, bb.m_radius = (1,2,3)
		BBox BBoxMS(EBBoxFlags bbox_flags, std::function<bool(LdrObject const&)> pred, m4x4 const* o2base_ = nullptr, ELdrFlags parent_flags = ELdrFlags::None) const;
		BBox BBoxMS(EBBoxFlags bbox_flags) const;

		// Return the bounding box for this object in world space.
		// If this is a top level object, this will be equivalent to 'm_o2p * BBoxMS()'
		// If not then, then the returned bbox will be transformed to the top level object space
		BBox BBoxWS(EBBoxFlags bbox_flags, std::function<bool(LdrObject const&)> pred) const;
		BBox BBoxWS(EBBoxFlags bbox_flags) const;

		// Add/Remove 'child' as a child of this object
		void AddChild(LdrObjectPtr& child);
		LdrObjectPtr RemoveChild(LdrObjectPtr& child);
		LdrObjectPtr RemoveChild(size_t i);
		void RemoveAllChildren();

		// True if this object or any child objects are currently animating
		bool IsAnimating() const;

		// Predicate for matching this object by context id
		struct MatchId
		{
			GUID m_id;
			MatchId(GUID const& id) :m_id(id) {}
			bool operator()(LdrObject const& obj) const { return obj.m_context_id == m_id; }
			bool operator()(LdrObject const* obj) const { return obj && obj->m_context_id == m_id; }
		};

		// Called when there are no more references to this object
		static void RefCountZero(RefCount<LdrObject>* doomed);
		long AddRef() const;
		long Release() const;
	};

	// Validate an ldr object pointer
	void Validate(LdrObject const* object);
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::rdr12::ldraw::tests
{
	PRUnitTestClass(FlipbookTests)
	{
		// Flipbook frame selection, using 4 frames at 2 fps so the sequence lasts 2 seconds
		static Flipbook Make(EAnimStyle style)
		{
			return Flipbook{ .m_style = style, .m_frame_rate = 2.0 };
		}

		PRUnitTestMethod(FrameBoundaries, Quick)
		{
			// Each frame starts exactly at k / frame_rate and the end time shows the last frame
			auto fb = Make(EAnimStyle::Once);
			PR_EXPECT(fb.FrameIndex(0.0, 4) == 0);
			PR_EXPECT(fb.FrameIndex(0.25, 4) == 0);
			PR_EXPECT(fb.FrameIndex(0.5, 4) == 1);
			PR_EXPECT(fb.FrameIndex(1.0, 4) == 2);
			PR_EXPECT(fb.FrameIndex(1.5, 4) == 3);
			PR_EXPECT(fb.FrameIndex(1.99, 4) == 3);
			PR_EXPECT(fb.FrameIndex(2.0, 4) == 3);

			// Seeking to a computed frame time must not round down to the previous frame
			PR_EXPECT(fb.FrameIndex(3 * (1.0 / 2.0) * (1.0 - 1e-12), 4) == 3);
		}
		PRUnitTestMethod(Duration, Quick)
		{
			// Animated styles need one frame period per frame; 'NoAnimation' only ever shows the first frame
			PR_EXPECT(Make(EAnimStyle::Once).Duration(4) == 2.0);
			PR_EXPECT(Make(EAnimStyle::Repeat).Duration(4) == 2.0);
			PR_EXPECT(Make(EAnimStyle::PingPong).Duration(4) == 2.0);
			PR_EXPECT(Make(EAnimStyle::NoAnimation).Duration(4) == 0.0);
			PR_EXPECT(Make(EAnimStyle::Once).Duration(0) == 0.0);
		}
		PRUnitTestMethod(Once, Quick)
		{
			// Times outside the sequence hold the first or last frame
			auto fb = Make(EAnimStyle::Once);
			PR_EXPECT(fb.FrameIndex(-1.0, 4) == 0);
			PR_EXPECT(fb.FrameIndex(10.0, 4) == 3);
		}
		PRUnitTestMethod(Repeat, Quick)
		{
			// The sequence restarts after its duration
			auto fb = Make(EAnimStyle::Repeat);
			PR_EXPECT(fb.FrameIndex(2.0, 4) == 0);
			PR_EXPECT(fb.FrameIndex(2.6, 4) == 1);
			PR_EXPECT(fb.FrameIndex(-0.25, 4) == 3);
		}
		PRUnitTestMethod(PingPong, Quick)
		{
			// The sequence plays forward and then backward
			auto fb = Make(EAnimStyle::PingPong);
			PR_EXPECT(fb.FrameIndex(1.75, 4) == 3);
			PR_EXPECT(fb.FrameIndex(2.25, 4) == 3);
			PR_EXPECT(fb.FrameIndex(2.75, 4) == 2);
			PR_EXPECT(fb.FrameIndex(3.75, 4) == 0);
			PR_EXPECT(fb.FrameIndex(4.25, 4) == 0);
		}
		PRUnitTestMethod(NoAnimation, Quick)
		{
			// The first frame is always shown
			auto fb = Make(EAnimStyle::NoAnimation);
			PR_EXPECT(fb.FrameIndex(1.5, 4) == 0);
		}
		PRUnitTestMethod(FrameCounts, Quick)
		{
			// No children means no visible frame, and a single child is always visible
			auto fb = Make(EAnimStyle::Repeat);
			PR_EXPECT(fb.FrameIndex(1.0, 0) == -1);
			PR_EXPECT(fb.FrameIndex(0.0, 1) == 0);
			PR_EXPECT(fb.FrameIndex(0.7, 1) == 0);
			PR_EXPECT(!Flipbook{});
			PR_EXPECT(!!fb);
		}
	};
}
#endif
