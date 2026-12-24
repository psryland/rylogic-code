//#define PR_VIEW3D_CREATE_STACKTRACE
using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Text.RegularExpressions;
using System.Threading;
using Rylogic.Common;
using Rylogic.Extn;
using Rylogic.Maths;
using Rylogic.Utility;
using HObject = System.IntPtr;
#if PR_UNITTESTS
using Rylogic.UnitTests;
#endif

namespace Rylogic.Gfx
{
	public sealed partial class View3d
	{
		/// <summary>Collect root-object placements and animation times for one render-owner update. Objects must remain live until Apply returns.</summary>
		public sealed class ObjectPresentationBatch
		{
			/// <summary>Blittable mirror of view3d::ObjectPresentation.</summary>
			[StructLayout(LayoutKind.Sequential)]
			private struct Entry
			{
				public HObject m_object;
				public m4x4 m_o2w;
				public double m_time_s;
				public int m_place;
				public int m_animate;
			}
			private Entry[] m_entries = [];
			private readonly List<Object> m_placed = [];
			private int m_count;

			/// <summary>Discard unsubmitted changes; retain the storage for the next update.</summary>
			public void Clear()
			{
				// Release managed object references; unused entries contain only values.
				m_placed.Clear();
				m_count = 0;
			}

			/// <summary>Queue either or both setters. Null leaves that field unchanged.</summary>
			public void Add(Object obj, m4x4? o2w, double? time_s)
			{
				// An object with nothing to update need not cross the boundary.
				if (o2w == null && time_s == null)
					return;

				// Placements have the same debug checks and O2P notifications as Object.O2WSet.
				if (o2w is { } transform)
				{
					// Deliver notifications after native state reflects the batch.
					Util.BreakIf(transform.w.w != 1.0f || !Math_.IsFinite(transform), "Invalid object transform");
					m_placed.Add(obj);
				}

				// Reuse the array across frames with the same population.
				if (m_count == m_entries.Length)
					Array.Resize(ref m_entries, Math.Max(4, checked(m_count * 2)));

				m_entries[m_count++] = new Entry { m_object = obj.Handle, m_o2w = o2w.GetValueOrDefault(), m_time_s = time_s.GetValueOrDefault(), m_place = o2w.HasValue ? 1 : 0, m_animate = time_s.HasValue ? 1 : 0 };
			}

			/// <summary>Apply all changes in insertion order, notify placed objects, and clear the batch. Do not modify the batch from a notification.</summary>
			public unsafe void Apply()
			{
				// An empty presentation needs neither a lock nor a native call.
				if (m_count == 0)
					return;

				// The pin lasts only for the synchronous native call.
				try
				{
					// Notify only objects whose transform was set, as the individual setter does.
					fixed (Entry* ptr = m_entries)
						View3D_ObjectsPresent(ptr, m_count);

					foreach (var obj in m_placed)
						obj.NotifyPropertyChanged(nameof(Object.O2P));
				}
				finally
				{
					// A throwing event handler must not replay old updates on a later frame.
					Clear();
				}
			}

			[DllImport(Dll)] private static extern unsafe void View3D_ObjectsPresent(Entry* updates, int count);
		}

		/// <summary>Object resource wrapper</summary>
		[DebuggerDisplay("{Description}")]
		public class Object :IDisposable, INotifyPropertyChanged
		{
			/// <summary>Populate the model synchronously. Neither the spans nor out_nugget may be used after the callback returns.</summary>
			public delegate VICount EditObjectCB(Span<Vertex> verts, Span<ushort> indices, AddNuggetCB out_nugget);
			/// <summary>Emit one nugget on the editing thread during the current callback only.</summary>
			public delegate void AddNuggetCB(ref Nugget nugget);
			private EditCB? m_edit_binding;

			/// <summary>
			/// Create objects given in an ldr string or file.
			/// If multiple objects are created, the handle returned is to the first object only
			/// 'ldr_script' - an ldr string, or filepath to a file containing ldr script
			/// 'file' - TRUE if 'ldr_script' is a filepath, FALSE if 'ldr_script' is a string containing ldr script
			/// 'context_id' - the context id to create the LdrObjects with
			/// 'async' - if objects should be created by a background thread
			/// 'include_paths' - is a comma separated list of include paths to use to resolve #include directives (or nullptr)
			/// 'module' - if non-zero causes includes to be resolved from the resources in that module</summary>
			public Object()
				:this("*group{}", false, null)
			{}
			public Object(string ldr_script, bool file, Guid? context_id)
				:this(ldr_script, file, context_id, null)
			{}
			public Object(string ldr_script, bool file, Guid? context_id, Includes? includes)
			{
				Owned = true;
				var inc = includes ?? new Includes();
				var ctx = context_id ?? Guid.NewGuid();
				Handle = View3D_ObjectCreateLdrW(ldr_script, file, ref ctx, ref inc);
				if (Handle == HObject.Zero)
					throw new Exception($"Failed to create object from script\r\n{ldr_script.Summary(100)}");
			}
			public Object(byte[] binary, Guid? context_id)
			{
				Owned = true;
				var ctx = context_id ?? Guid.NewGuid();
				using var pin = Marshal_.Pin(binary, GCHandleType.Pinned);
				Handle = View3D_ObjectCreateLdrB(pin.Pointer, binary.LongLength, ref ctx);
				if (Handle == HObject.Zero)
					throw new Exception($"Failed to create object from binary script data");
			}

			/// <summary>Create an object from a P3D file</summary>
			/// <remarks>
			/// 'texture_resolver' supplies the image bytes for texture ids in the model. An id must name the same bytes for the lifetime of the
			/// renderer, because a texture already loaded for an id is reused without calling the resolver.
			/// </remarks>
			public Object(string name, uint colour, string p3d_filepath, Guid? context_id, Func<string, byte[]?>? texture_resolver = null)
			{
				Owned = true;
				var ctx = context_id ?? Guid.NewGuid();
				using var resolver = new TextureResolver(texture_resolver);
				Handle = resolver.CheckResult(View3D_ObjectCreateP3DFile(name, colour, p3d_filepath, resolver.Callback, ref ctx));
				if (Handle == HObject.Zero)
					throw new Exception($"Failed to create object from p3d model file: '{p3d_filepath}'");
			}

			/// <summary>Create an object from P3D model data. See the P3D file constructor for the 'texture_resolver' contract.</summary>
			public Object(string name, uint colour, byte[] p3d_data, Guid? context_id, Func<string, byte[]?>? texture_resolver = null)
			{
				Owned = true;
				var ctx = context_id ?? Guid.NewGuid();

				using var pin = Marshal_.Pin(p3d_data, GCHandleType.Pinned);
				using var resolver = new TextureResolver(texture_resolver);
				Handle = resolver.CheckResult(View3D_ObjectCreateP3DStream(name, colour, p3d_data.Length, pin.Pointer, resolver.Callback, ref ctx));
				if (Handle == HObject.Zero)
					throw new Exception($"Failed to create object from p3d model data stream");
			}

			/// <summary>Staging data for models with content-addressed textures. Dispose the set before shutting down View3D.</summary>
			public sealed class PreparedP3D : Microsoft.Win32.SafeHandles.SafeHandleZeroOrMinusOneIsInvalid
			{
				// A parsed scene can be consumed only once.
				private readonly bool[] m_available;

				/// <summary>Prepare models in parallel. Both delegates must support concurrent calls and supply all referenced content.</summary>
				public PreparedP3D(int count, Func<int, byte[]> read_model, Func<string, byte[]?> read_texture, int parallelism) : base(true)
				{
					// Each worker owns its input pins. Join all workers before freeing a failed set or exposing it for upload.
					m_available = new bool[count];
					SetHandle(View3D_P3DCreateSet(count));
					if (IsInvalid)
						throw new InvalidOperationException("Failed to allocate P3D scene storage.");

					try
					{
						// No renderer calls are required from the delegates.
						System.Threading.Tasks.Parallel.For(0, count, new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = parallelism }, index =>
						{
							// The native call borrows both the stream and all resolved images until it returns.
							var data = read_model(index);
							using var pin = Marshal_.Pin(data, GCHandleType.Pinned);
							using var resolver = new TextureResolver(read_texture);
							var error = View3D_P3DPrepare(this, index, (nuint)data.Length, pin.Pointer, resolver.Callback);
							resolver.Failure?.Throw();
							if (error != IntPtr.Zero)
								throw new InvalidDataException($"Failed to prepare P3D model {index}: {Marshal.PtrToStringAnsi(error)}");

							m_available[index] = true;
						});
					}
					catch
					{
						// A partially decoded set cannot be used.
						Dispose();
						throw;
					}
				}

				/// <summary>Consume one prepared model on the render owner. The returned object outlives the set.</summary>
				public Object CreateObject(int index, string name, uint colour, Guid? context_id = null)
				{
					// A failed upload also consumes the geometry.
					if (!m_available[index])
						throw new InvalidOperationException($"P3D model {index} has already been consumed.");

					m_available[index] = false;
					var ctx = context_id ?? Guid.NewGuid();
					var obj = View3D_ObjectCreatePreparedP3D(this, index, name, colour, ref ctx);
					if (obj == HObject.Zero)
						throw new InvalidOperationException($"Failed to create prepared P3D model '{name}'.");

					return new Object(obj, true);
				}

				/// <summary>Release the CPU data, including any models not uploaded.</summary>
				protected override bool ReleaseHandle()
				{
					// Release decoded data and references to shared texture resources.
					View3D_P3DDeleteSet(handle);
					return true;
				}
			}

			/// <summary>Create a background that shows 'cube_map' behind all scene geometry, centred on the camera at the far plane.</summary>
			/// <remarks>The sky retains the cube map and uses its orientation. Object transforms are ignored.</remarks>
			public Object(string name, CubeMap cube_map, Guid? context_id)
			{
				Owned = true;
				var ctx = context_id ?? Guid.NewGuid();
				Handle = View3D_ObjectCreateSkybox(name, cube_map.Handle, ref ctx);
				if (Handle == HObject.Zero)
					throw new Exception($"Failed to create skybox '{name}'");
			}

			/// <summary>Presents a managed texture lookup to native code as a callback over pinned image bytes.</summary>
			/// <remarks>
			/// Native code keeps the returned pointers until model creation completes, so every array handed out is pinned
			/// for the lifetime of this object rather than for the duration of one lookup.
			/// </remarks>
			private sealed class TextureResolver :IDisposable
			{
				private readonly Func<string, byte[]?>? m_resolve;
				private readonly List<GCHandle> m_pinned;

				// The delegate is stored so it is not collected while native code still holds the function pointer.
				private readonly ResolveTextureCBInternal.FuncCB? m_callback;
				public System.Runtime.ExceptionServices.ExceptionDispatchInfo? Failure { get; private set; }

				public TextureResolver(Func<string, byte[]?>? resolve)
				{
					m_resolve = resolve;
					m_pinned = [];
					m_callback = resolve != null ? Resolve : null;
				}

				/// <summary>The native callback, empty when no managed resolver was supplied.</summary>
				public ResolveTextureCBInternal Callback => new() { m_ctx = IntPtr.Zero, m_cb = m_callback };

				/// <summary>Release an incomplete import before propagating a managed lookup failure.</summary>
				public HObject CheckResult(HObject obj)
				{
					// The native stream importer can return an object even when a resolver failed.
					if (Failure == null)
						return obj;

					if (obj != HObject.Zero)
						View3D_ObjectDelete(obj);

					Failure.Throw();
					return HObject.Zero;
				}

				/// <summary>Look up one texture id and hand out pinned bytes, reporting an unknown id as a null pointer.</summary>
				private IntPtr Resolve(IntPtr ctx, string texture_id, out ulong size)
				{
					// Never unwind a managed read failure through a native callback.
					size = 0;
					byte[]? data;
					try
					{
						// The caller owns the content lookup.
						data = m_resolve?.Invoke(texture_id);
					}
					catch (Exception ex)
					{
						// Rethrow the original error once native code returns.
						Failure ??= System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(ex);
						return IntPtr.Zero;
					}
					if (data == null || data.Length == 0)
						return IntPtr.Zero;

					var handle = GCHandle.Alloc(data, GCHandleType.Pinned);
					m_pinned.Add(handle);
					size = (ulong)data.Length;
					return handle.AddrOfPinnedObject();
				}

				public void Dispose()
				{
					foreach (var handle in m_pinned)
						handle.Free();

					m_pinned.Clear();
				}
			}

			/// <summary>Create from buffer</summary>
			public Object(string name, uint colour, int vcount, int icount, int ncount, Vertex[] verts, ushort[] indices, Nugget[] nuggets, Guid? context_id)
			{
				Owned = true;
				var ctx = context_id ?? Guid.NewGuid();

				// Serialise the verts/indices to a memory buffer
				using var vbuf = Marshal_.Pin(verts, GCHandleType.Pinned);
				using var ibuf = Marshal_.Pin(indices, GCHandleType.Pinned);
				using var nbuf = Marshal_.ArrayToPtr(EHeap.HGlobal, nuggets);
				Handle = View3D_ObjectCreate(name, colour, vcount, icount, ncount, vbuf.Pointer, ibuf.Pointer, nbuf.Value.Ptr, ref ctx);
				if (Handle == HObject.Zero) throw new System.Exception($"Failed to create object '{name}' from provided buffers");
			}

			/// <summary>Create an object via callback</summary>
			public Object(string name, uint colour, int vcount, int icount, int ncount, EditObjectCB edit_cb, Guid? context_id)
			{
				// Creation uses the same synchronous geometry callback as subsequent edits.
				Owned = true;
				var ctx = context_id ?? Guid.NewGuid();
				var binding = new EditCB { m_edit_cb = edit_cb };
				try
				{
					// The initial model can borrow this binding until creation returns.
					Handle = View3D_ObjectCreateWithCallback(name, colour, vcount, icount, ncount, binding.m_callback, ref ctx);
				}
				finally
				{
					// Release the caller even when initial geometry generation fails.
					binding.m_edit_cb = null;
					m_edit_binding = binding;
				}
				if (Handle == HObject.Zero) throw new Exception($"Failed to create object '{name}' via edit callback");
			}

			/// <summary>Attach to an existing object handle</summary>
			public Object(HObject handle, bool owned = false)
			{
				Owned = owned;
				Handle = handle;
			}

			/// <summary>Dispose</summary>
			public void Dispose()
			{
				Dispose(true);
				GC.SuppressFinalize(this);
			}
			protected virtual void Dispose(bool _)
			{
				Util.BreakIf(Util.IsGCFinalizerThread, "Disposing in the GC finalizer thread");
				if (Handle == HObject.Zero) return;
				if (Owned) View3D_ObjectDelete(Handle);
				Handle = HObject.Zero;
			}

			/// <summary>The object handle for this object</summary>
			public HObject Handle;

			/// <summary>True if the view3d object is destroyed when this instance is disposed</summary>
			public bool Owned;

			/// <summary>User data attached to the object</summary>
			public object? Tag { get; set; }

			/// <summary>Object name</summary>
			public string Name
			{
				get => View3D_ObjectNameGet(Handle);
				set
				{
					View3D_ObjectNameSet(Handle, value);
					NotifyPropertyChanged(nameof(Name));
				}
			}

			/// <summary>Get the type of Ldr object this is</summary>
			public string Type
			{
				get => View3D_ObjectTypeGet(Handle);
			}

			/// <summary>Get/Set the visibility of this object (set applies to all child objects as well)</summary>
			public bool Visible
			{
				get => VisibleGet(string.Empty);
				set => VisibleSet(value, string.Empty);
			}

			/// <summary>Get/Set the visibility of this object (set applies to all child objects as well)</summary>
			public Colour32 Colour
			{
				get => ColourGet(false, null);
				set => ColourSet(value, string.Empty);
			}

			/// <summary>Get/Set the base colour of this object</summary>
			public Colour32 BaseColour
			{
				get => ColourGet(true, null);
				set => ColourSet(true, value, null);
			}

			/// <summary>Get/Set the reflectivity for this object when viewed straight on. Reflection rises to a full mirror at grazing angles. (set applies to all child objects as well)</summary>
			public float Reflectivity
			{
				get => ReflectivityGet(string.Empty);
				set => ReflectivitySet(value, string.Empty);
			}

			/// <summary>Get/Set wire-frame mode for this object(set applies to all child objects as well)</summary>
			public bool Wireframe
			{
				get => WireframeGet(string.Empty);
				set => WireframeSet(value, string.Empty);
			}

			/// <summary>Get/Set 'show normals' mode for this object(set applies to all child objects as well)</summary>
			public bool ShowNormals
			{
				get => ShowNormalsGet(string.Empty);
				set => ShowNormalsSet(value, string.Empty);
			}

			/// <summary>Get/Set the state flags for this object</summary>
			public ELdrFlags Flags
			{
				get => FlagsGet(string.Empty);
				set
				{
					FlagsSet(~ELdrFlags.None, false);
					FlagsSet(value, true);
				}
			}

			/// <summary>Get/Set sort group for this object</summary>
			public ESortGroup SortGroup
			{
				get => SortGroupGet(string.Empty);
				set => SortGroupSet(value, string.Empty);
			}

			/// <summary>Get/Set the nugget flags for the first nugget for this object</summary>
			public ENuggetFlag NuggetFlags
			{
				get => NuggetFlagsGet(string.Empty);
				set
				{
					NuggetFlagsSet(~ENuggetFlag.None, false, string.Empty);
					NuggetFlagsSet(value, true, string.Empty);
				}
			}

			/// <summary>Get/Set the nugget tint colour for the first nugget for this object</summary>
			public Colour32 NuggetTint
			{
				get => NuggetTintGet(string.Empty);
				set => NuggetTintSet(value, string.Empty);
			}

			/// <summary>Get or set the UV-free procedural surface for the first nugget, or null to restore its ordinary PBR channels.</summary>
			public ProceduralSurface? NuggetProceduralSurface
			{
				get
				{
					// Address the first nugget through the same selector used by the explicit methods.
					return NuggetProceduralSurfaceGet(string.Empty);
				}
				set
				{
					// Null removes only the procedural component while retaining the promoted PBR material.
					if (value is ProceduralSurface surface)
						NuggetProceduralSurfaceSet(surface, string.Empty);
					else
						NuggetProceduralSurfaceClear(string.Empty);
				}
			}

			/// <summary>The context id that this object belongs to</summary>
			public Guid ContextId
			{
				get => View3D_ObjectContextIdGet(Handle);
			}

			/// <summary>Change the model for this object</summary>
			public void UpdateModel(string ldr_script, EUpdateObject flags = EUpdateObject.All)
			{
				View3D_ObjectUpdate(Handle, ldr_script, flags);
			}

			/// <summary>Modify the model synchronously. Reuse the caller's delegate for repeated edits.</summary>
			public void Edit(EditObjectCB edit_cb)
			{
				// Take the binding out of circulation so a nested or concurrent call gets its own output destination.
				var binding = Interlocked.Exchange(ref m_edit_binding, null) ?? new EditCB();
				try
				{
					// Only the GPU upload is asynchronous; native EditModel finishes invoking this callback before returning.
					binding.m_edit_cb = edit_cb;
					View3D_ObjectEdit(Handle, binding.m_callback);
				}
				finally
				{
					// Keep only the bound adapters, not the caller or its captured state.
					binding.m_edit_cb = null;
					Interlocked.Exchange(ref m_edit_binding, binding);
				}
			}

			/// <summary>Get/Set the object to parent transform of the root object</summary>
			public m4x4 O2P
			{
				get => O2PGet(null);
				set => O2PSet(value, null);
			}

			/// <summary>Get the model space bounding box of this object</summary>
			public BBox BBoxMS(EBBoxFlags bbox_flags)
			{
				return View3D_ObjectBBoxMS(Handle, bbox_flags);
			}

			/// <summary>Return the object that is the root parent of this object (possibly itself)</summary>
			public Object? Root
			{
				get
				{
					var root = View3D_ObjectGetRoot(Handle);
					return root != HObject.Zero ? new Object(root, false) : null;
				}
			}

			/// <summary>Return the object that is the immediate parent of this object</summary>
			public Object? Parent
			{
				get
				{
					var parent = View3D_ObjectGetParent(Handle);
					return parent != HObject.Zero ? new Object(parent, false) : null;
				}
			}

			/// <summary>Return true if 'obj' is a decendant of this object</summary>
			public bool IsDescendant(Object obj)
			{
				return View3D_ObjectIsDescendant(obj.Handle, Handle);
			}

			/// <summary>Return a child object of this object</summary>
			public Object? Child(string name)
			{
				var child = View3D_ObjectGetChildByName(Handle, name);
				return child != HObject.Zero ? new Object(child, false) : null;
			}
			public Object? Child(int index)
			{
				var child = View3D_ObjectGetChildByIndex(Handle, index);
				return child != HObject.Zero ? new Object(child, false) : null;
			}

			/// <summary>Return the number of child objects of this object</summary>
			public int ChildCount => View3D_ObjectChildCount(Handle);

			/// <summary>Return a list of all the child objects of this object</summary>
			public IList<Object> Children
			{
				get
				{
					if (Handle == HObject.Zero) return Array.Empty<Object>();
					var objects = new List<Object>(capacity: ChildCount);
					bool CB(IntPtr ctx, IntPtr obj) { objects.Add(new Object(obj)); return true; }
					View3D_ObjectEnumChildren(Handle, new EnumObjectsCB { m_cb = CB });
					return objects.ToArray();
				}
			}

			/// <summary>Recursively apply some operation to an object and it's children</summary>
			public bool Apply(Func<Object, bool> func, string? name = null, Object? obj = null)
			{
				if (obj == null)
				{
					obj = this;
				}
				if (name == null)
				{
					if (!func(obj))
						return false;
				}
				else if (name == string.Empty)
				{
					if (!func(obj)) return false;
					foreach (var child in obj.Children)
						if (!Apply(func, name, child))
							return false;
				}
				else
				{
					if ((name[0] == '#' && Regex.IsMatch(obj.Name, name.Substring(1))) || obj.Name == name)
					{
						if (!func(obj))
							return false;
					}
					foreach (var child in obj.Children)
					{
						if (!Apply(func, name, child))
							return false;
					}
				}
				return true;
			}

			/// <summary>Create a new Object that shares the model (but not transform) of this object</summary>
			public Object CreateInstance()
			{
				var handle = View3D_ObjectCreateInstance(Handle);
				if (handle == HObject.Zero)
					throw new Exception("Failed to create object instance");

				return new Object(handle, true);
			}

			// Notes:
			//  - Methods with a 'name' parameter apply an operation on this object
			//    or any of its child objects that match 'name'. If 'name' is null,
			//    then the change is applied to this object only. If 'name' is "",
			//    then the change is applied to this object and all children recursively.
			//	  Otherwise, the change is applied to all child objects that match name.
			//  - If 'name' begins with '#' then the name parameter is treated as a regular
			//    expression.

			/// <summary>
			/// Get/Set the object to world transform for this object or the first child object that matches 'name'.
			/// If 'name' is null, then the state of the root object is returned
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression.
			/// Note, setting the o2w for a child object positions the object in world space rather than parent space
			/// (internally the appropriate O2P transform is calculated to put the object at the given O2W location)</summary>
			public m4x4 O2WGet(string? name = null)
			{
				return View3D_ObjectO2WGet(Handle, name);
			}
			public void O2WSet(m4x4 o2w, string? name = null)
			{
				Util.BreakIf(o2w.w.w != 1.0f, "Invalid object transform");
				Util.BreakIf(!Math_.IsFinite(o2w), "Invalid object transform");
				View3D_ObjectO2WSet(Handle, ref o2w, name);
				NotifyPropertyChanged(nameof(O2P));
			}

			/// <summary>
			/// Get/Set the object to parent transform for this object or any of its child objects that match 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public m4x4 O2PGet(string? name = null)
			{
				return View3D_ObjectO2PGet(Handle, name);
			}
			public void O2PSet(m4x4 o2p, string? name = null)
			{
				Util.BreakIf(o2p.w.w != 1.0f, "Invalid object transform");
				Util.BreakIf(!Math_.IsFinite(o2p), "Invalid object transform");
				View3D_ObjectO2PSet(Handle, ref o2p, name);
				NotifyPropertyChanged(nameof(O2P));
			}
			/// <summary>
			/// Get/Set the animation time of this object or any of its child objects that match 'name' (see O2PGet for the format of 'name').
			/// Animated objects in a window have their time set from the window's animation clock each animation step.</summary>
			public double AnimTimeGet(string? name = null)
			{
				return View3D_ObjectAnimTimeGet(Handle, name);
			}
			public void AnimTimeSet(double time_s, string? name = null)
			{
				View3D_ObjectAnimTimeSet(Handle, time_s, name);
			}

			/// <summary>
			/// Drive the skinned model of this object, or of child objects that match 'name', from bone poses published with 'PoseSnapshotPublish'.
			/// Rendering interpolates between the two most recent snapshots using the object's animation time, and holds the pose outside that interval.
			/// Each object needs its own snapshots, so call this on each instance rather than on a shared source object.</summary>
			public void PoseSnapshotsCreate(string? name = null)
			{
				View3D_ObjectPoseSnapshotsCreate(Handle, name);
			}

			/// <summary>
			/// Publish a bone pose at 'time_s', in object animation time. 'time_s' must increase with each call.
			/// 'bones' are bone-to-parent transforms without scale, in skeleton bone order, with one entry per skeleton bone.</summary>
			public void PoseSnapshotPublish(ReadOnlySpan<m4x4> bones, double time_s, string? name = null)
			{
				View3D_ObjectPoseSnapshotPublish(Handle, ref MemoryMarshal.GetReference(bones), bones.Length, time_s, name);
			}

			/// <summary>
			/// Convert 'bones', bone-to-parent transforms in skeleton bone order, to object-space skinning matrices for the skeleton of the first
			/// skinned model in this object (or child objects matching 'name'). 'palette' receives one matrix per bone, in the layout of a population
			/// skin-pose palette. Both spans contain 'frame_count' complete poses, frame-major. At least one frame is required.</summary>
			public void SkinningPalettes(ReadOnlySpan<m4x4> bones, int frame_count, Span<m4x4> palette, string? name = null)
			{
				// The native side validates the bone count against the skeleton
				if (palette.Length != bones.Length)
					throw new ArgumentException("The palette needs one matrix per bone", nameof(palette));

				View3D_ObjectSkinningPalettes(Handle, ref MemoryMarshal.GetReference(bones), bones.Length, frame_count, ref MemoryMarshal.GetReference(palette), name);
			}

			/// <summary>
			/// Get/Set the visibility of this object or any of its child objects that match 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public bool VisibleGet(string? name = null)
			{
				return View3D_ObjectVisibilityGet(Handle, name);
			}
			public void VisibleSet(bool vis, string? name = null)
			{
				var prev = Visible;
				View3D_ObjectVisibilitySet(Handle, vis, name);
				if (prev != Visible)
				{
					NotifyPropertyChanged(nameof(Visible));
					NotifyPropertyChanged(nameof(Flags));
				}
			}

			/// <summary>
			/// Get/Set wireframe mode for this objector any of its child objects that match 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public bool WireframeGet(string? name = null)
			{
				return View3D_ObjectWireframeGet(Handle, name);
			}
			public void WireframeSet(bool vis, string? name = null)
			{
				var prev = Wireframe;
				View3D_ObjectWireframeSet(Handle, vis, name);
				if (prev != Wireframe)
				{
					NotifyPropertyChanged(nameof(Wireframe));
					NotifyPropertyChanged(nameof(Flags));
				}
			}

			/// <summary>
			/// Get/Set 'show normals' mode for this object or any of its child objects that match 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public bool ShowNormalsGet(string? name = null)
			{
				return View3D_ObjectNormalsGet(Handle, name);
			}
			public void ShowNormalsSet(bool vis, string? name = null)
			{
				var prev = ShowNormals;
				View3D_ObjectNormalsSet(Handle, vis, name);
				if (prev != ShowNormals)
				{
					NotifyPropertyChanged(nameof(ShowNormals));
					NotifyPropertyChanged(nameof(Flags));
				}
			}
			/// <summary>
			/// Get/Set the object flags
			/// See LdrObject::Apply for docs on the format of 'name'</summary>
			public ELdrFlags FlagsGet(string? name = null)
			{
				return View3D_ObjectFlagsGet(Handle, name);
			}
			public void FlagsSet(ELdrFlags flags, bool state, string? name = null)
			{
				var prev = Flags;
				View3D_ObjectFlagsSet(Handle, flags, state, name);
				if (prev != Flags)
				{
					NotifyPropertyChanged(nameof(Flags));
					NotifyPropertyChanged(nameof(Wireframe));
					NotifyPropertyChanged(nameof(ShowNormals));
					NotifyPropertyChanged(nameof(Visible));
				}
			}

			/// <summary>
			/// Get/Set the object sort group.
			/// See LdrObject::Apply for docs on the format of 'name'</summary>
			public ESortGroup SortGroupGet(string? name = null)
			{
				return View3D_ObjectSortGroupGet(Handle, name);
			}
			public void SortGroupSet(ESortGroup group, string? name = null)
			{
				var prev = SortGroup;
				View3D_ObjectSortGroupSet(Handle, group, name);
				if (prev != SortGroup)
				{
					NotifyPropertyChanged(nameof(SortGroup));
				}
			}

			/// <summary>
			/// Get/Set the nugget flags for a nugget within this object
			/// See LdrObject::Apply for docs on the format of 'name'</summary>
			public ENuggetFlag NuggetFlagsGet(string? name = null, int index = 0)
			{
				return View3D_ObjectNuggetFlagsGet(Handle, name, index);
			}
			public void NuggetFlagsSet(ENuggetFlag flags, bool state, string? name = null, int index = 0)
			{
				var prev = NuggetFlags;
				View3D_ObjectNuggetFlagsSet(Handle, flags, state, name, index);
				if (prev != NuggetFlags)
				{
					NotifyPropertyChanged(nameof(NuggetFlags));
				}
			}

			/// <summary>
			/// Get/Set the nugget tint colour for a nugget within this object
			/// See LdrObject::Apply for docs on the format of 'name'</summary>
			public Colour32 NuggetTintGet(string? name = null, int index = 0)
			{
				return View3D_ObjectNuggetTintGet(Handle, name, index);
			}
			public void NuggetTintSet(Colour32 tint, string? name = null, int index = 0)
			{
				var prev = NuggetTint;
				View3D_ObjectNuggetTintSet(Handle, tint, name, index);
				if (prev != NuggetTint)
				{
					NotifyPropertyChanged(nameof(NuggetTint));
				}
			}

			/// <summary>Return the procedural surface for a selected nugget, or null when none is assigned.</summary>
			public ProceduralSurface? NuggetProceduralSurfaceGet(string? name = null, int index = 0)
			{
				// Translate the native optional-result convention into a nullable managed value.
				return View3D_ObjectNuggetProceduralSurfaceGet(Handle, out var surface, name, index) ? surface : null;
			}

			/// <summary>Assign a UV-free procedural surface to a selected nugget.</summary>
			public void NuggetProceduralSurfaceSet(ProceduralSurface surface, string? name = null, int index = 0)
			{
				// Assign model-owned material state and notify bindings for the common first-nugget property.
				View3D_ObjectNuggetProceduralSurfaceSet(Handle, ref surface, name, index);
				NotifyPropertyChanged(nameof(NuggetProceduralSurface));
			}

			/// <summary>Clear the procedural surface from a selected nugget.</summary>
			public void NuggetProceduralSurfaceClear(string? name = null, int index = 0)
			{
				// Remove only the procedural component and notify bindings for the common first-nugget property.
				View3D_ObjectNuggetProceduralSurfaceClear(Handle, name, index);
				NotifyPropertyChanged(nameof(NuggetProceduralSurface));
			}

			/// <summary>
			/// Assign a normal map to a selected nugget, promoting it to a PBR material if needed. The map uses the nugget's first texture coordinate.
			/// Red/green hold X/Y encoded as (n + 1) / 2. See ENormalMapSpace for how the samples are interpreted.
			/// </summary>
			public void NuggetNormalMapSet(Texture normal_map, Sampler sampler, ENormalMapSpace space, float scale = 1.0f, string? name = null, int index = 0)
			{
				// The renderer holds its own references to both resources.
				View3D_ObjectNuggetNormalMapSet(Handle, normal_map.Handle, sampler.Handle, space, scale, name, index);
			}

			/// <summary>Remove the normal map from a selected nugget.</summary>
			public void NuggetNormalMapClear(string? name = null, int index = 0)
			{
				// Null resources leave the material with an empty normal-map slot.
				View3D_ObjectNuggetNormalMapSet(Handle, IntPtr.Zero, IntPtr.Zero, ENormalMapSpace.Tangent, 1.0f, name, index);
			}

			/// <summary>
			/// Assign a normal map to this object's instance material override, with the same encoding as NuggetNormalMapSet. Only this object changes;
			/// the shared model and other instances of it keep their materials. Without an existing override, the override starts as a PBR copy of
			/// nugget 'index's material. The override replaces the material of every nugget of the model, and population prototypes created from this
			/// object use it too.
			/// </summary>
			public void MaterialOverrideNormalMapSet(Texture normal_map, Sampler sampler, ENormalMapSpace space, float scale = 1.0f, string? name = null, int index = 0)
			{
				// The renderer holds its own references to both resources.
				View3D_ObjectMaterialOverrideNormalMapSet(Handle, normal_map.Handle, sampler.Handle, space, scale, name, index);
			}

			/// <summary>
			/// Remove the normal map from this object's instance material override, so the surface uses its interpolated vertex normals. Only this object
			/// changes. Without an existing override, the override starts as a PBR copy of nugget 'index's material.
			/// </summary>
			public void MaterialOverrideNormalMapClear(string? name = null, int index = 0)
			{
				// Null resources leave the override with an empty normal-map slot.
				View3D_ObjectMaterialOverrideNormalMapSet(Handle, IntPtr.Zero, IntPtr.Zero, ENormalMapSpace.Tangent, 1.0f, name, index);
			}

			/// <summary>
			/// Replace the shader overlays for 'step' in this object's instance material override with 'shader'. Only this object changes, as for
			/// MaterialOverrideNormalMapSet. A procedural shader must be created for 'step' and may only replace the PBR forward pixel shaders.
			/// Buffered models, including GPU-generated vertex buffers, are supported. ProceduralVertexId models are rejected without changing their material.
			/// ProceduralConstantsSet and the other procedural setters on this object also reach the shader.
			/// </summary>
			public void MaterialOverrideShaderSet(ERenderStep step, IntPtr shader, string? name = null, int index = 0)
			{
				// The override holds its own reference to the shader.
				if (shader == IntPtr.Zero)
					throw new ArgumentNullException(nameof(shader), "Use MaterialOverrideShaderClear to remove the shader");

				View3D_ObjectMaterialOverrideShaderSet(Handle, step, shader, name, index);
			}

			/// <summary>
			/// Remove the shader overlays for 'step' from this object's instance material override. Only this object changes.
			/// The vertex-source restrictions of MaterialOverrideShaderSet also apply.
			/// </summary>
			public void MaterialOverrideShaderClear(ERenderStep step, string? name = null, int index = 0)
			{
				// A null shader removes the step's overlays.
				View3D_ObjectMaterialOverrideShaderSet(Handle, step, IntPtr.Zero, name, index);
			}

			/// <summary>
			/// Assign a tint mask to a selected nugget, promoting it to a PBR material if needed. The mask uses the nugget's first texture coordinate.
			/// Red is a linear weight: 1 = the object and population instance tint colours the base colour, 0 = the base colour is kept.
			/// The same mask scales ColourBlendSet's RGB blend weight.
			/// The tint alpha still applies everywhere. The nugget tint (material base colour) is not masked.
			/// </summary>
			public void NuggetTintMaskSet(Texture tint_mask, Sampler sampler, string? name = null, int index = 0)
			{
				// The renderer holds its own references to both resources.
				View3D_ObjectNuggetTintMaskSet(Handle, tint_mask.Handle, sampler.Handle, name, index);
			}

			/// <summary>Remove the tint mask from a selected nugget, so the tint colours the whole surface.</summary>
			public void NuggetTintMaskClear(string? name = null, int index = 0)
			{
				// Null resources leave the material with an empty tint-mask slot.
				View3D_ObjectNuggetTintMaskSet(Handle, IntPtr.Zero, IntPtr.Zero, name, index);
			}

			/// <summary>Assign a tileable slope map as detail normals of a simple-material nugget. New assignments start with no layers.</summary>
			public void NuggetDetailNormalsSet(Texture slope_map, Sampler sampler, string? name = null, int index = 0)
			{
				// The renderer holds its own references to both resources.
				View3D_ObjectNuggetDetailNormalsSet(Handle, slope_map.Handle, sampler.Handle, name, index);
			}

			/// <summary>Remove detail normals from a selected nugget.</summary>
			public void NuggetDetailNormalsClear(string? name = null, int index = 0)
			{
				// Null resources remove the component.
				View3D_ObjectNuggetDetailNormalsSet(Handle, IntPtr.Zero, IntPtr.Zero, name, index);
			}

			/// <summary>
			/// Replace the detail-normal layers of this object's nuggets. Cheap enough to call every frame. At most 4 layers.
			/// 'base_slope_variance' (non-negative) is the mean square slope of roughness finer than every layer.
			/// </summary>
			public void DetailNormalLayersSet(DetailNormalLayer[] layers, float base_slope_variance)
			{
				// Layers are shared by the materials, so no material is replaced.
				View3D_ObjectDetailNormalLayersSet(Handle, layers, layers.Length, base_slope_variance);
			}

			/// <summary>Vary this object's detail-normal layers over its surface with 'map', or remove the map with null. The object keeps its own reference.</summary>
			public void DetailStrengthMapSet(DetailStrengthMap? map)
			{
				// The layers are shared by the materials, so no material is replaced.
				View3D_ObjectDetailStrengthMapSet(Handle, map?.Handle ?? IntPtr.Zero);
			}

			/// <summary>
			/// Replace the buffer at 'slot' (0 or 1) of every procedural shader on this object's own nuggets, or unbind it with null. Later frames bind
			/// the new buffer. Slot 0 is the object's own buffer, which ProceduralBufferWrite and ProceduralBufferDispatch update. The shaders take their own
			/// references. The caller keeps the buffer contents valid until the frames that use them have finished on the graphics queue
			/// (see View3d.AddGfxQueueSyncPoint). The buffer must rest in D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE whenever the graphics queue is not
			/// updating it. A shader that declares a slot must not be drawn while no buffer is bound there.</summary>
			public void ProceduralBufferSet(int slot, Rylogic.D3D12.ResourceLease? buffer)
			{
				// The pointer is pinned only for the call; View3D adds its own reference.
				if (buffer == null)
				{
					View3D_ObjectProceduralBufferSet(Handle, slot, IntPtr.Zero);
					return;
				}
				using var borrowed = buffer.Borrow();
				View3D_ObjectProceduralBufferSet(Handle, slot, borrowed.Handle);
			}

			/// <summary>
			/// Replace the texture at 'slot' (0 to 3) of every procedural shader with a forward pixel family on this object's own nuggets, or unbind it
			/// with null. Later frames bind the texture at element 'slot' of VIEW3D_PROCEDURAL_TEXTURE_REGISTER, sampled with the stock anisotropic
			/// wrapping sampler. Unbound slots read zero. The shaders take their own references.</summary>
			public void ProceduralTextureSet(int slot, Texture? texture)
			{
				// View3D adds its own reference, so the caller may dispose its texture afterwards.
				View3D_ObjectProceduralTextureSet(Handle, slot, texture?.Handle ?? IntPtr.Zero);
			}

			/// <summary>
			/// Overwrite part of each distinct slot 0 buffer bound to the procedural shaders on this object's own nuggets, starting at byte 'offset'.
			/// The copy runs on the graphics queue between the frames already submitted and later frames, so no frame sees a partial write.
			/// 'offset' and the byte size of 'data' must be multiples of 4, with 'data' not empty, inside every such buffer. Other queues must not
			/// use the buffers while this work is in flight.</summary>
			public unsafe void ProceduralBufferWrite<T>(long offset, ReadOnlySpan<T> data) where T : unmanaged
			{
				// The data is pinned only for the call; View3D copies it to its upload memory.
				fixed (T* ptr = data)
					View3D_ObjectProceduralBufferWrite(Handle, checked((nuint)offset), (IntPtr)ptr, checked((nuint)(data.Length * sizeof(T))));
			}

			/// <summary>
			/// Run a compiled compute shader once over each distinct slot 0 buffer bound to the procedural shaders on this object's own nuggets. The shader
			/// sees a copy of 'constants' (1 to 65536 bytes) at b0 and the whole buffer as a RWByteAddressBuffer at u0. The dispatch runs on the
			/// graphics queue between the frames already submitted and later frames. Each buffer must allow unordered access.</summary>
			public unsafe void ProceduralBufferDispatch<T>(ReadOnlySpan<byte> cs_bytecode, ReadOnlySpan<T> constants, int groups_x, int groups_y, int groups_z) where T : unmanaged
			{
				// The bytecode and constants are pinned only for the call; View3D copies them.
				fixed (byte* cs = cs_bytecode)
				fixed (T* cb = constants)
					View3D_ObjectProceduralBufferDispatch(Handle, (IntPtr)cs, checked((nuint)cs_bytecode.Length), (IntPtr)cb, checked((nuint)(constants.Length * sizeof(T))), groups_x, groups_y, groups_z);
			}

			/// <summary>
			/// Get/Set the colour of this object or the first child object that matches 'name'.
			/// 'base_colour', if true returns the objects base colour, if false, returns the current colour.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public Colour32 ColourGet(bool base_colour, string? name = null)
			{
				return View3D_ObjectColourGet(Handle, base_colour, name);
			}
			public void ColourSet(bool base_colour, Colour32 colour, string? name = null, EColourOp op = EColourOp.Overwrite, float op_value = 0.0f)
			{
				var prev = base_colour ? BaseColour : Colour;
				View3D_ObjectColourSet(Handle, base_colour, colour, name, op, op_value);
				if (prev != (base_colour ? BaseColour : Colour))
				{
					NotifyPropertyChanged(nameof(Colour));
				}
			}
			public void ColourSet(Colour32 colour, string? name = null)
			{
				ColourSet(false, colour, name);
			}

			/// <summary>Return the first selected packed target and weight, or zero when no object matches.</summary>
			public Colour32 ColourBlendGet(string? name = null)
			{
				// Return the original sRGB channel encoding for round-trip callers.
				return View3D_ObjectColourBlendGet(Handle, name);
			}

			/// <summary>
			/// Blend stock-shader surface RGB after material, vertex, and texture colour, before lighting.
			/// Blend RGB is an sRGB target decoded at shader upload; blend alpha is a linear UNORM8 weight (A/255), not opacity.
			/// A bound nugget tint mask scales the RGB blend weight; without a mask, blending covers the whole surface.
			/// Alpha 0 disables the override, 128 gives 128/255, and 255 fully selects the target. Original opacity and sorting are unchanged.
			/// Custom pixel shaders must apply the colour_blend constant and any mask themselves.
			/// The default packed value is zero. Name follows ColourSet.
			/// ResetColour affects tint only; disable this independent override by setting blend alpha to zero.</summary>
			public void ColourBlendSet(Colour32 blend, string? name = null)
			{
				// Apply the packed target and weight to the selected instance scope.
				View3D_ObjectColourBlendSet(Handle, blend, name);
			}

			/// <summary>Return the emissive scale of the first selected object, or one when no object matches.</summary>
			public float EmissiveScaleGet(string? name = null)
			{
				// Read the instance-owned scale through the DLL boundary.
				return View3D_ObjectEmissiveScaleGet(Handle, name);
			}

			/// <summary>
			/// Multiply the material emissive colour of the selected objects in the stock PBR and ray-traced shaders.
			/// One (the default) keeps the authored emission and zero turns it off. The scale belongs to each instance,
			/// so copies of one model can glow independently. Custom pixel shaders must apply the emissive_scale constant themselves.
			/// Name follows ColourSet.</summary>
			public void EmissiveScaleSet(float scale, string? name = null)
			{
				// Apply the scale to the selected instance scope.
				View3D_ObjectEmissiveScaleSet(Handle, scale, name);
			}

			/// <summary>Return the soft depth of the first selected object, or zero when no object matches.</summary>
			public float SoftDepthGet(string? name = null)
			{
				// Read the instance-owned depth through the DLL boundary.
				return View3D_ObjectSoftDepthGet(Handle, name);
			}

			/// <summary>
			/// Set the view depth, in world units, over which transparent fragments of the selected objects fade to zero alpha as they
			/// approach the opaque scene behind them. Zero (the default) keeps hard intersections. Applies to the stock transparent
			/// pixel shaders and to procedural families built with the stock entry-point macros. 'depth' must be non-negative.
			/// Name follows ColourSet.</summary>
			public void SoftDepthSet(float depth, string? name = null)
			{
				// Apply the depth to the selected instance scope.
				View3D_ObjectSoftDepthSet(Handle, depth, name);
			}

			/// <summary>Return the additive fraction of the first selected object, or zero when no object matches.</summary>
			public float AdditiveFractionGet(string? name = null)
			{
				// Read the instance-owned fraction through the DLL boundary.
				return View3D_ObjectAdditiveFractionGet(Handle, name);
			}

			/// <summary>
			/// Set the fraction of the light (colour times alpha) of the selected objects' weighted transparent fragments that adds to the scene
			/// behind them; only the rest blends over it. Overlapping additive fragments brighten each other rather than average, which suits
			/// glowing effects such as flames. Zero (the default) is a normal blend and one is purely additive. Sorted transparency ignores it.
			/// 'fraction' must be in [0,1]. Name follows ColourSet.</summary>
			public void AdditiveFractionSet(float fraction, string? name = null)
			{
				// Apply the fraction to the selected instance scope.
				View3D_ObjectAdditiveFractionSet(Handle, fraction, name);
			}

			/// <summary>
			/// Draw the model of 'source' (not its children) into shadow maps in place of the model of this object (or child objects matching 'name';
			/// see ColourSet). Null 'source' restores the object's own shadow. A simpler model makes shadow drawing cheaper while the object keeps its
			/// detail on screen. A skinned shadow model is posed by this object's pose, so it must use the same skeleton. Instances created from this
			/// object copy the setting. Remove the object from every scene before calling this, then re-add it, because this call may release the
			/// last reference to the previous shadow model and that model must not be in any drawlist.
			/// </summary>
			public void ShadowModelSet(Object? source, string? name = null)
			{
				// Apply the shadow model to the selected instance scope.
				View3D_ObjectShadowModelSet(Handle, source?.Handle ?? HObject.Zero, name);
			}

			/// <summary>
			/// Get/Set the screen-door dither word of stock-shader draws of this object (or child objects matching 'name'; see ColourSet).
			/// Zero (the default) draws every pixel. Build words with 'Population.DitherWord' to cross-fade this object with a population instance.</summary>
			public uint DitherGet(string? name = null)
			{
				// Return the first matching object's word
				return View3D_ObjectDitherGet(Handle, name);
			}
			public void DitherSet(uint dither, string? name = null)
			{
				// Apply the word to the selected instance scope
				View3D_ObjectDitherSet(Handle, dither, name);
			}

			/// <summary>
			/// Reset the colour to the base colour for this object or any of its child objects that match 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public void ResetColour(string? name = null)
			{
				View3D_ObjectResetColour(Handle, name);
				NotifyPropertyChanged(nameof(Colour));
			}

			/// <summary>
			/// Get/Set the reflectivity of this object or the first child object that matches 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public float ReflectivityGet(string? name = null)
			{
				return View3D_ObjectReflectivityGet(Handle, name);
			}
			public void ReflectivitySet(float reflectivity, string? name = null)
			{
				View3D_ObjectReflectivitySet(Handle, reflectivity, name);
				NotifyPropertyChanged(nameof(Reflectivity));
			}

			/// <summary>
			/// Set the texture on this object or any of its child objects that match 'name'.
			/// If 'name' is null, then the state change is applied to this object only
			/// If 'name' is "", then the state change is applied to this object and all children recursively
			/// Otherwise, the state change is applied to all child objects that match name.
			/// If 'name' begins with '#' then the remainder of the name is treated as a regular expression</summary>
			public void SetTexture(Texture tex, string? name = null)
			{
				View3D_ObjectSetTexture(Handle, tex.Handle, name);
			}

			/// <summary>String description of the object</summary>
			public string Description => $"{Name} ChildCount={ChildCount} Vis={Visible} Flags={Flags}";
			public override string ToString()
			{
				return Description;
			}

			/// <summary>Binding support</summary>
			public event PropertyChangedEventHandler? PropertyChanged;
			public void NotifyPropertyChanged(string prop_name)
			{
				PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(prop_name));
				ObjectChanged?.Invoke(this, new PropertyChangedEventArgs(prop_name));
			}
			public void Refresh() => NotifyPropertyChanged(string.Empty);

			/// <summary>Raised when any object is changed</summary>
			public static event PropertyChangedEventHandler? ObjectChanged;

			/// <summary>Wrapper for converting EditObjectCB to EditObjectCBInternal</summary>
			unsafe private sealed class EditCB
			{
				public EditObjectCB? m_edit_cb;
				public readonly EditObjectCBInternal m_callback;
				private readonly AddNuggetCB m_add_nugget;
				private AddNuggetCBInternal m_output;
				private IntPtr m_function;
				private AddNuggetCBInternal.FuncCB? m_write;

				/// <summary>Bind both directions of one synchronous edit.</summary>
				public EditCB()
				{
					// Bind once without capturing either the caller or a native stack address.
					m_callback = new EditObjectCBInternal { m_cb = EditObjectCallback };
					m_add_nugget = AddNugget;
				}

				/// <summary>Borrow the native geometry and output destination for one edit.</summary>
				private VICount EditObjectCallback(IntPtr ctx, int vcount, int icount, IntPtr vptr, IntPtr iptr, AddNuggetCBInternal out_nugget)
				{
					// Convert IntPtr to a Span<Vertex> (direct memory access)
					var verts = new Span<Vertex>((Vertex*)vptr, vcount);
					var indices = new Span<ushort>((ushort*)iptr, icount);
					try
					{
						// The output context points at EditModel's local nugget vector.
						m_output = out_nugget;
						return m_edit_cb!(verts, indices, m_add_nugget);
					}
					finally
					{
						// Invalidate the destination even if the caller retained the managed emit delegate.
						m_output = default;
					}
				}

				/// <summary>Forward a nugget to the active edit's destination.</summary>
				private void AddNugget(ref Nugget nugget)
				{
					// Reject calls outside the native callback rather than accessing an expired destination.
					if (m_output.m_cb == IntPtr.Zero)
						throw new InvalidOperationException("Nuggets can only be submitted during an edit.");

					// Reuse the function adapter, never the native stack context. A nested edit has its own binding.
					if (m_function != m_output.m_cb)
					{
						// Native may supply a different writer for a different edit.
						m_write = Marshal.GetDelegateForFunctionPointer<AddNuggetCBInternal.FuncCB>(m_output.m_cb);
						m_function = m_output.m_cb;
					}
					m_write!(m_output.m_ctx, ref nugget);
				}
			}

#if PR_UNITTESTS
			/// <summary>Exercise the managed adapter without a renderer or a native exception boundary.</summary>
			[TestFixture]
			public sealed class TestEditBinding
			{
				/// <summary>A nested failure must not redirect the outer edit or leave a live output callback behind.</summary>
				[Test]
				public void OutputIsScopedToInvocation()
				{
					// Native output contexts distinguish the two destinations even though the function is shared.
					var calls = new List<int>();
					AddNuggetCBInternal.FuncCB write = (IntPtr ctx, ref Nugget _) =>
					{
						// Record which native context would receive this nugget.
						calls.Add(ctx.ToInt32());
					};
					var function = Marshal.GetFunctionPointerForDelegate(write);
					var outer = new EditCB();
					var inner = new EditCB();
					AddNuggetCB? expired = null;
					var nugget = default(Nugget);
					inner.m_edit_cb = (_, _, emit) =>
					{
						// Fail after the first write to exercise callback cleanup.
						expired = emit;
						emit(ref nugget);
						throw new InvalidOperationException();
					};
					outer.m_edit_cb = (_, _, emit) =>
					{
						// An inner failure must not affect the enclosing native destination.
						emit(ref nugget);
						Assert.Throws<InvalidOperationException>(() => inner.m_callback.m_cb(default, 0, 0, default, default, new AddNuggetCBInternal { m_ctx = new IntPtr(2), m_cb = function }));
						Assert.Throws<InvalidOperationException>(() => expired!(ref nugget));
						emit(ref nugget);
						return default;
					};

					// Only the two outer writes and the one inner write may reach the native stand-in.
					outer.m_callback.m_cb(default, 0, 0, default, default, new AddNuggetCBInternal { m_ctx = new IntPtr(1), m_cb = function });
					GC.KeepAlive(write);
					Assert.Equal(new[] { 1, 2, 1 }, calls);
				}
			}
#endif

			#region Equals
			public static bool operator ==(Object? lhs, Object? rhs)
			{
				return ReferenceEquals(lhs, rhs) || Equals(lhs, rhs);
			}
			public static bool operator !=(Object? lhs, Object? rhs)
			{
				return !(lhs == rhs);
			}
			public bool Equals(Object? rhs)
			{
				return rhs != null && Handle == rhs.Handle;
			}
			public override bool Equals(object? rhs)
			{
				return Equals(rhs as Object);
			}
			public override int GetHashCode()
			{
				return Handle.GetHashCode();
			}
			#endregion
		}
	}
}
