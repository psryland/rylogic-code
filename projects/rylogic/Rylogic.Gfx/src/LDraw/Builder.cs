//***********************************************
// LineDrawer helper
//  Copyright (c) Rylogic Ltd 2008
//***********************************************

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using Rylogic.Common;
using Rylogic.Gfx;
using Rylogic.Maths;

namespace Rylogic.LDraw
{
	[Flags] public enum ESaveFlags
	{
		None             = 0,
		Binary           = 1 << 0,
		Flat             = 1 << 1, // I.e. not pretty
		Append           = 1 << 2,
		NoThrowOnFailure = 1 << 8,
	}

	public class Builder
	{
		/// <summary>Access the objects already in the builder</summary>
		public readonly List<Builder> Objects = [];

		/// <summary>Reset the builder</summary>
		public Builder Clear(int count = -1)
		{
			if (count >= 0 && count < Objects.Count)
				Objects.RemoveRange(count, Objects.Count - count);
			else
				Objects.Clear();
	
			return this;
		}

		/// <summary>Create child object</summary>
		public LdrBox Box(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrBox();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrChart Chart(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrChart();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrCircle Circle(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrCircle();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrCommands Commands()
		{
			var child = new LdrCommands();
			Objects.Add(child);
			return child;
		}
		public LdrCone Cone(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrCone();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrConvexHull ConvexHull(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrConvexHull();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrCoordFrame CoordFrame(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrCoordFrame();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrCylinder Cylinder(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrCylinder();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrEquation Equation(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrEquation();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrFrustum Frustum(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrFrustum();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrGrid Grid(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrGrid();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrGroup Group(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrGroup();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrInstance Instance(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrInstance();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrLightSource LightSource(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrLightSource();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrLine Line(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrLine();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrLineBox LineBox(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrLineBox();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrMesh Mesh(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrMesh();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrModel Model(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrModel();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrPie Pie(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrPie();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrPoint Point(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrPoint();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrPolygon Polygon(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrPolygon();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrPlane Plane(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrPlane();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrQuad Quad(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrQuad();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrRect Rect(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrRect();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrRibbon Ribbon(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrRibbon();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrSphere Sphere(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrSphere();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrText Text(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrText();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrTriangle Triangle(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrTriangle();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}
		public LdrTube Tube(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var child = new LdrTube();
			Objects.Add(child);
			return child.name(name ?? new()).colour(colour ?? new());
		}

		/// <summary>Switch data stream modes</summary>
		public LdrBinaryStream BinaryStream()
		{
			var child = new LdrBinaryStream();
			Objects.Add(child);
			return child;
		}
		public LdrTextStream TextStream()
		{
			var child = new LdrTextStream();
			Objects.Add(child);
			return child;
		}

		/// <summary>Serialise to ldraw script</summary>
		public override string ToString()
		{
			var res = new TextWriter();
			WriteTo(res);
			return res.ToString();
		}
		public string ToString(bool pretty)
		{
			var res = ToString();
			if (pretty) FormatScript(res);
			return res;
		}

		/// <summary>Serialise to ldraw text</summary>
		public MemoryStream ToText()
		{
			var res = new TextWriter();
			WriteTo(res);
			return res.ToText();
		}

		/// <summary>Serialise to ldraw binary</summary>
		public MemoryStream ToBinary()
		{
			var res = new BinaryWriter();
			WriteTo(res);
			return res.ToBinary();
		}

		/// <summary>Serialise to 'res'</summary>
		public virtual void WriteTo(IWriter res)
		{
			foreach (var obj in Objects)
				obj.WriteTo(res);
		}

		/// <summary>Write to a file</summary>
		public void Save(string filepath, ESaveFlags flags = ESaveFlags.None)
		{
			try
			{
				var rng = new Random();
				var tmp_path = Path_.CombinePath(Path.GetDirectoryName(filepath) ?? string.Empty, $"{(uint)rng.Next()}.tmp");
				if (!Path_.IsValidFilepath(tmp_path, true))
					throw new Exception("Failed to create temporary file path for LDraw save");

				// Guess flags based on filepath
				if (flags == ESaveFlags.None)
				{
					if (filepath.EndsWith(".bdr", StringComparison.OrdinalIgnoreCase))
						flags = ESaveFlags.Binary;
				}

				var binary = flags.HasFlag(ESaveFlags.Binary);
				var append = flags.HasFlag(ESaveFlags.Append);
				var flat = flags.HasFlag(ESaveFlags.Flat);

				if (Path.GetDirectoryName(tmp_path) is string directory)
					Directory.CreateDirectory(directory);

				using (var file = File.Open(tmp_path, append ? FileMode.Append : FileMode.Create))
				{
					var mem = binary ? ToBinary() : ToText();
					if (!binary && !flat) mem = FormatScript(mem);
					mem.CopyTo(file);
				}

				var outpath = filepath;
				if (Path.GetExtension(outpath) == string.Empty)
					outpath = Path.ChangeExtension(outpath, binary ? ".bdr" : ".ldr");

				if (File.Exists(outpath))
					File.Replace(tmp_path, outpath, null);
				else
					File.Move(tmp_path, outpath);
			}
			catch (Exception ex)
			{
				if (!flags.HasFlag(ESaveFlags.NoThrowOnFailure)) throw;
				Debug.WriteLine($"Failed to save LDraw file to '{filepath}': {ex.Message}");
			}
		}

		// Pretty format Ldraw script
		public static string FormatScript(string str)
		{
			var res = new StringBuilder(str.Length);
			var last = '\0';
			var indent = 0;
			foreach (var c in str)
			{
				if (c == '{')
				{
					++indent;
					res.Append(c);
					res.Append('\n',1).Append('\t', indent);
				}
				else if (c == '}')
				{
					--indent;
					res.Append('\n',1).Append('\t', indent);
					res.Append(c);
				}
				else
				{
					if (last == '}')
						res.Append('\n',1).Append('\t', indent);

					res.Append(c);
				}
				last = c;
			}
			return res.ToString();
		}

		// Pretty format Ldraw script from UTF8 MemoryStream
		public static MemoryStream FormatScript(MemoryStream utf8)
		{
			utf8.Position = 0;
			var result = new MemoryStream();
			using var reader = new StreamReader(utf8, Encoding.UTF8, detectEncodingFromByteOrderMarks: false, bufferSize: 1024, leaveOpen: true);
			using var writer = new StreamWriter(result, Encoding.UTF8, bufferSize: 1024, leaveOpen: true);
			writer.Write(FormatScript(reader.ReadToEnd()));
			writer.Flush();
			result.Position = 0;
			return result;
		}
	}
	public class LdrBase<TDerived> : Builder where TDerived : LdrBase<TDerived>
	{
		protected Serialiser.Name m_name = new();
		protected Serialiser.Colour m_colour = new();
		protected Serialiser.Colour m_group_tint = new();
		protected Serialiser.O2W m_o2w = new();
		protected Serialiser.Wireframe m_wire = new();
		protected Serialiser.AxisId m_axis_id = new();
		protected Serialiser.Solid m_solid = new();
		protected Serialiser.Hidden m_hidden = new();
		protected Serialiser.ZTest m_ztest = new();
		protected Serialiser.ZWrite m_zwrite = new();
		protected Serialiser.Reflectivity m_reflectivity = new();
		protected Serialiser.ScreenSpace m_screen_space = new();
		private LdrTransform? m_bake = null;
		private LdrFont? m_font = null;
		private LdrRootAnimation? m_root_anim = null;
		private LdrFlipbook? m_flipbook = null;

		/// <summary>Object name</summary>
		public TDerived name(Serialiser.Name name)
		{
			m_name = name;
			return (TDerived)this;
		}

		/// <summary>Object colour</summary>
		public TDerived colour(Serialiser.Colour colour)
		{
			m_colour = colour;
			return (TDerived)this;
		}

		/// <summary>Object colour mask</summary>
		public TDerived group_tint(Serialiser.Colour colour)
		{
			m_group_tint = colour;
			m_group_tint.m_kw = EKeyword.GroupTint;
			return (TDerived)this;
		}

		/// <summary>Object to world transform</summary>
		public TDerived o2w(m4x4 o2w)
		{
			m_o2w.m_mat = o2w * m_o2w.m_mat;
			return (TDerived)this;
		}
		public TDerived o2w(m3x3 rot, v4 pos)
		{
			return o2w(new m4x4(rot, pos));
		}
		public TDerived ori(v4 dir, AxisId axis)
		{
			return ori(m3x3.Rotation(axis.Axis.xyz, dir.xyz));
		}
		public TDerived ori(m3x3 rot)
		{
			return o2w(rot, v4.Origin);
		}
		public TDerived ori(Quat q)
		{
			return o2w(m4x4.Transform(q, v4.Origin));
		}
		public TDerived pos(float x, float y, float z)
		{
			return o2w(m4x4.Translation(x, y, z));
		}
		public TDerived pos(v4 pos)
		{
			return o2w(m4x4.Translation(pos.xyz));
		}
		public TDerived pos(v3 pos)
		{
			return this.pos(pos.w1);
		}
		public TDerived scale(float s)
		{
			return scale(s, s, s);
		}
		public TDerived scale(float sx, float sy, float sz)
		{
			return ori(m3x3.Scale(sx, sy, sz));
		}
		public TDerived scale(v4 s)
		{
			return ori(m3x3.Scale(s.x, s.y, s.z));
		}
		public TDerived euler(float pitch_deg, float yaw_deg, float roll_deg)
		{
			return ori(m3x3.RotationDeg(pitch_deg, yaw_deg, roll_deg));
		}

		/// <summary>Wire frame</summary>
		public TDerived wireframe(bool w = true)
		{
			m_wire = new(w);
			return (TDerived)this;
		}

		/// <summary>Axis Id</summary>
		public TDerived axis(AxisId axis_id)
		{
			m_axis_id = new(axis_id);
			return (TDerived)this;
		}

		/// <summary>Solid</summary>
		public TDerived solid(bool solid = true)
		{
			m_solid = new(solid);
			return (TDerived)this;
		}

		/// <summary>Solid</summary>
		public TDerived hide(bool hidden = true)
		{
			m_hidden = new(hidden);
			return (TDerived)this;
		}

		/// <summary>NoZTest</summary>
		public TDerived ztest(bool on = true)
		{
			m_ztest = new(on);
			return (TDerived)this;
		}
		
		/// <summary>NoZWrite</summary>
		public TDerived zwrite(bool on = true)
		{
			m_zwrite = new(on);
			return (TDerived)this;
		}

		/// <summary>Bake a transform into the object</summary>
		public LdrTransform bake()
		{
			m_bake ??= new(EKeyword.BakeTransform);
			return m_bake;
		}
		public TDerived bake(Action<LdrTransform> a)
		{
			a(bake());
			return (TDerived)this;
		}
		
		/// <summary>The text font</summary>
		public LdrFont font()
		{
			m_font ??= new();
			return m_font;
		}
		public TDerived font(Action<LdrFont> a)
		{
			a(font());
			return (TDerived)this;
		}

		/// <summary>Reflectivity amount</summary>
		public TDerived reflectivity(float amount)
		{
			m_reflectivity = new(amount);
			return (TDerived)this;
		}

		/// <summary>Screen space rendering</summary>
		public TDerived screen_space(bool on = true)
		{
			m_screen_space = new(on);
			return (TDerived)this;
		}

		/// <summary>Root animation</summary>
		public LdrRootAnimation root_anim()
		{
			m_root_anim ??= new();
			return m_root_anim;
		}
		public TDerived root_anim(Action<LdrRootAnimation> a)
		{
			a(root_anim());
			return (TDerived)this;
		}

		/// <summary>Show the children of this object one at a time, as animation frames</summary>
		public LdrFlipbook flipbook()
		{
			m_flipbook ??= new();
			return m_flipbook;
		}
		public TDerived flipbook(Action<LdrFlipbook> a)
		{
			a(flipbook());
			return (TDerived)this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter writer)
		{
			writer.Append(m_axis_id, m_wire, m_solid, m_hidden, m_group_tint, m_reflectivity, m_screen_space, m_ztest, m_zwrite, m_o2w);
			if (m_font != null) m_font.WriteTo(writer);
			if (m_bake != null) m_bake.WriteTo(writer);
			if (m_root_anim != null) m_root_anim.WriteTo(writer);
			if (m_flipbook != null) m_flipbook.WriteTo(writer);
			base.WriteTo(writer);
		}
	}

	// Modifiers
	public class LdrTransform(EKeyword kw)
	{
		private EKeyword m_kw = kw;
		private Serialiser.O2W m_o2w = new();

		public LdrTransform o2w(m4x4 o2w)
		{
			m_o2w.m_mat = o2w * m_o2w.m_mat;
			return this;
		}
		public LdrTransform o2w(m3x3 rot, v4 pos)
		{
			return o2w(new m4x4(rot, pos));
		}
		public LdrTransform ori(v4 dir, AxisId axis)
		{
			return ori(m3x3.Rotation(axis.Axis.xyz, dir.xyz));
		}
		public LdrTransform ori(m3x3 rot)
		{
			return o2w(rot, v4.Origin);
		}
		public LdrTransform ori(Quat q)
		{
			return o2w(m4x4.Transform(q, v4.Origin));
		}
		public LdrTransform pos(float x, float y, float z)
		{
			return o2w(m4x4.Translation(x, y, z));
		}
		public LdrTransform pos(v4 pos)
		{
			return o2w(m4x4.Translation(pos));
		}
		public LdrTransform pos(v3 pos)
		{
			return this.pos(pos.w1);
		}
		public LdrTransform scale(float s)
		{
			return scale(s, s, s);
		}
		public LdrTransform scale(float sx, float sy, float sz)
		{
			return ori(m3x3.Scale(sx, sy, sz));
		}
		public LdrTransform scale(v4 s)
		{
			return ori(m3x3.Scale(s.x, s.y, s.z));
		}
		public LdrTransform euler(float pitch_deg, float yaw_deg, float roll_deg)
		{
			return ori(m3x3.RotationDeg(pitch_deg, yaw_deg, roll_deg));
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			res.Write(m_kw, m_o2w);
		}
	}
	public class LdrTexture
	{
		private string m_filepath = string.Empty;
		private View3d.EAddrMode[] m_addr = [View3d.EAddrMode.Wrap, View3d.EAddrMode.Wrap];
		private View3d.EFilter m_filter = View3d.EFilter.Linear;
		private Serialiser.Alpha m_has_alpha = new();
		private Serialiser.O2W m_t2s = new();

		// Texture filepath
		public LdrTexture path(string filepath)
		{
			m_filepath = filepath;
			return this;
		}

		// Addressing mode
		public LdrTexture addr(View3d.EAddrMode addr_mode)
		{
			return addr(addr_mode, addr_mode);
		}
		public LdrTexture addr(View3d.EAddrMode addrU, View3d.EAddrMode addrV)
		{
			m_addr[0] = addrU;
			m_addr[1] = addrV;
			return this;
		}

		// Filtering mode
		public LdrTexture filter(View3d.EFilter filter)
		{
			m_filter = filter;
			return this;
		}

		// Texture to surface transform
		public LdrTexture t2s(Serialiser.O2W t2s)
		{
			m_t2s = t2s;
			return this;
		}

		// Has alpha flag
		public LdrTexture alpha(Serialiser.Alpha has_alpha)
		{
			m_has_alpha = has_alpha;
			return this;
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			if (m_filepath.Length == 0) return;
			res.Write(EKeyword.Texture, () =>
			{
				res.Write(EKeyword.FilePath, $"\"{m_filepath}\"");
				res.Write(EKeyword.Addr, m_addr[0], m_addr[1]);
				res.Write(EKeyword.Filter, m_filter);
				res.Append(m_has_alpha);
				res.Append(m_t2s);
			});
		}
	}
	public class LdrAnimation
	{
		private RangeI? m_frame_range = null;
		private bool m_no_translation = false;
		private bool m_no_rotation = false;

		/// <summary>Limit frame range</summary>
		public LdrAnimation frame_range(int beg, int end)
		{
			m_frame_range = new RangeI(beg, end);
			return this;
		}
		public LdrAnimation frame(int frame)
		{
			return frame_range(frame, frame + 1);
		}

		// Anim flags
		public LdrAnimation no_translation(bool on = true)
		{
			m_no_translation = on;
			return this;
		}
		public LdrAnimation no_rotation(bool on = true)
		{
			m_no_rotation = on;
			return this;
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Animation, () =>
			{
				if (m_frame_range is RangeI range)
				{
					if (range.Count == 1)
						res.Write(EKeyword.Frame, range.Beg);
					else
						res.Write(EKeyword.FrameRange, range.Beg, range.End);
				}
				if (m_no_translation)
				{
					res.Write(EKeyword.NoTranslation);
				}
				if (m_no_rotation)
				{
					res.Write(EKeyword.NoRotation);
				}
			});
		}
	}
	public class LdrMontage
	{
		/// <summary>A frame reference within a montage</summary>
		public struct FrameEntry
		{
			public int m_source_index;
			public int m_frame_number;
			public float? m_duration;
			public m4x4? m_o2w;
		}

		private List<string> m_anim_sources = [];
		private List<FrameEntry> m_frame_entries = [];
		private string? m_style = null;
		private float? m_stretch = null;
		private float? m_time_bias = null;
		private bool m_no_translation = false;
		private bool m_no_rotation = false;
		private bool m_hide_when_not_animating = false;

		/// <summary>Add an additional animation source file (indices 1, 2, ...)</summary>
		public LdrMontage anim_source(string filepath)
		{
			m_anim_sources.Add(filepath);
			return this;
		}

		/// <summary>Add a frame reference</summary>
		public LdrMontage frame(int source_index, int frame_number, float? duration = null, m4x4? o2w = null)
		{
			m_frame_entries.Add(new FrameEntry
			{
				m_source_index = source_index,
				m_frame_number = frame_number,
				m_duration = duration,
				m_o2w = o2w,
			});
			return this;
		}

		/// <summary>Set the playback style</summary>
		public LdrMontage style(string style)
		{
			m_style = style;
			return this;
		}

		/// <summary>Set the playback speed multiplier</summary>
		public LdrMontage stretch(float stretch)
		{
			m_stretch = stretch;
			return this;
		}

		/// <summary>Set the time bias</summary>
		public LdrMontage time_bias(float bias)
		{
			m_time_bias = bias;
			return this;
		}

		/// <summary>Disable root bone translation</summary>
		public LdrMontage no_translation(bool on = true)
		{
			m_no_translation = on;
			return this;
		}

		/// <summary>Disable root bone rotation</summary>
		public LdrMontage no_rotation(bool on = true)
		{
			m_no_rotation = on;
			return this;
		}

		/// <summary>Hide the model when not animating</summary>
		public LdrMontage hide_when_not_animating(bool on = true)
		{
			m_hide_when_not_animating = on;
			return this;
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Montage, () =>
			{
				foreach (var src in m_anim_sources)
					res.Write(EKeyword.AnimSource, $"\"{src}\"");

				foreach (var entry in m_frame_entries)
				{
					res.Write(EKeyword.Frame, () =>
					{
						res.Append(entry.m_source_index, entry.m_frame_number);
						if (entry.m_duration is float duration)
							res.Write(EKeyword.Period, duration);
						if (entry.m_o2w is m4x4 o2w)
							res.Write(EKeyword.O2W, () => res.Write(EKeyword.M4x4, () => res.Append(o2w)));
					});
				}

				if (m_style != null) res.Write(EKeyword.Style, m_style);
				if (m_stretch != null) res.Write(EKeyword.Stretch, m_stretch.Value);
				if (m_time_bias != null) res.Write(EKeyword.TimeBias, m_time_bias.Value);
				if (m_no_translation) res.Write(EKeyword.NoTranslation);
				if (m_no_rotation) res.Write(EKeyword.NoRotation);
				if (m_hide_when_not_animating) res.Write(EKeyword.HideWhenNotAnimating);
			});
		}
	}
	public class LdrFont
	{
		private string? m_name = null;
		private float? m_size = null;
		private Colour32? m_colour = null;
		private int? m_weight = null;
		private string? m_style = null;
		private int? m_stretch = null;
		private bool? m_underline = null;
		private bool? m_strikeout = null;

		public LdrFont name(string name)
		{
			m_name = !string.IsNullOrEmpty(name) ? name : null;
			return this;
		}
		public LdrFont size(double sz)
		{
			m_size = sz != 0 ? (float)sz : null;
			return this;
		}
		public LdrFont colour(Colour32 col)
		{
			m_colour = col != Colour32.Zero ? col : null;
			return this;
		}
		public LdrFont weight(int w)
		{
			m_weight = w != 0 ? w : null;
			return this;
		}
		public LdrFont style(string s)
		{
			m_style = !string.IsNullOrEmpty(s) ? s : null;
			return this;
		}
		public LdrFont stretch(int s)
		{
			m_stretch = s != 0 ? s : null;
			return this;
		}
		public LdrFont underline(bool on = true)
		{
			m_underline = on ? true : null;
			return this;
		}
		public LdrFont strikeout(bool on = true)
		{
			m_strikeout = on ? true : null;
			return this;
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Font, () =>
			{
				if (m_name != null)
					res.Write(EKeyword.Name, "\"", m_name, "\"");
				if (m_size != null)
					res.Write(EKeyword.Size, m_size.Value);
				if (m_colour != null)
					res.Write(EKeyword.Colour, m_colour.Value);
				if (m_weight != null)
					res.Write(EKeyword.Weight, m_weight.Value);
				if (m_style != null)
					res.Write(EKeyword.Style, m_style);
				if (m_stretch != null)
					res.Write(EKeyword.Stretch, m_stretch.Value);
				if (m_underline != null)
					res.Write(EKeyword.Underline, m_underline.Value);
				if (m_strikeout != null)
					res.Write(EKeyword.Strikeout, m_strikeout.Value);
			});
		}
	}
	public class LdrRootAnimation
	{
		private string? m_style = null;
		private float? m_period = null;
		private v4? m_velocity = null;
		private v4? m_accel = null;
		private v4? m_ang_velocity = null;
		private v4? m_ang_accel = null;

		public LdrRootAnimation style(string style)
		{
			m_style = style;
			return this;
		}
		public LdrRootAnimation period(float period)
		{
			m_period = period;
			return this;
		}
		public LdrRootAnimation velocity(v4 vel)
		{
			m_velocity = vel;
			return this;
		}
		public LdrRootAnimation accel(v4 acc)
		{
			m_accel = acc;
			return this;
		}
		public LdrRootAnimation ang_velocity(v4 ang_vel)
		{
			m_ang_velocity = ang_vel;
			return this;
		}
		public LdrRootAnimation ang_accel(v4 ang_acc)
		{
			m_ang_accel = ang_acc;
			return this;
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			res.Write(EKeyword.RootAnimation, () =>
			{
				if (m_style != null) res.Write(EKeyword.Style, m_style);
				if (m_period != null) res.Write(EKeyword.Period, m_period.Value);
				if (m_velocity is v4 vel) res.Write(EKeyword.Velocity, vel.xyz);
				if (m_accel is v4 acc) res.Write(EKeyword.Accel, acc.xyz);
				if (m_ang_velocity is v4 ang_vel) res.Write(EKeyword.AngVelocity, ang_vel.xyz);
				if (m_ang_accel is v4 ang_acc) res.Write(EKeyword.AngAccel, ang_acc.xyz);
			});
		}
	}

	/// <summary>Shows the direct children of an object one at a time, using the animation time to choose the visible child</summary>
	public class LdrFlipbook
	{
		// Unset properties use the parser defaults
		private string? m_style = null;
		private float? m_frame_rate = null;

		/// <summary>Playback style: NoAnimation|Once|Repeat|PingPong</summary>
		public LdrFlipbook style(string style)
		{
			m_style = style;
			return this;
		}

		/// <summary>Frames per second</summary>
		public LdrFlipbook frame_rate(float frames_per_second)
		{
			m_frame_rate = frames_per_second;
			return this;
		}

		// Write to 'out'
		public void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Flipbook, () =>
			{
				if (m_style != null) res.Write(EKeyword.Style, m_style);
				if (m_frame_rate != null) res.Write(EKeyword.FrameRate, m_frame_rate.Value);
			});
		}
	}

	// Object types
	public class LdrBinaryStream : LdrBase<LdrBinaryStream>
	{
		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.BinaryStream);
		}
	}
	public class LdrBox : LdrBase<LdrBox>
	{
		private class BoxData
		{
			public v4 m_whd;
			public v4? m_pos;
			public Colour32? m_col;
		}
		private readonly List<BoxData> m_boxes = [];

		public LdrBox box(v4 whd, v4? pos = null, Colour32? col = null)
		{
			m_boxes.Add(new BoxData{ m_whd = whd, m_pos = pos, m_col = col });
			return this;
		}
		public LdrBox box(float w, float h, float d, v4? pos = null, Colour32? col = null)
		{
			return box(new v4(w, h, d, 0), pos, col);
		}
		public LdrBox box(float s, v4? pos = null, Colour32? col = null)
		{
			return box(new v4(s, s, s, 0), pos, col);
		}
		public LdrBox box(BBox bbox)
		{
			if (bbox == BBox.Reset) return this;
			return box(2 * bbox.Radius, bbox.Centre);
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			var single = m_boxes.Count == 1 && m_boxes[0].m_pos == null && m_boxes[0].m_col == null;
			var per_item_colour = m_boxes.Any(x => x.m_col != null);

			res.Write(single ? EKeyword.Box : EKeyword.BoxList, m_name, m_colour, () =>
			{
				if (single)
				{
					res.Write(EKeyword.Data, m_boxes[0].m_whd.xyz);
				}
				else
				{
					if (per_item_colour)
						res.Write(EKeyword.PerItemColour);

					res.Write(EKeyword.Data, () =>
					{
						foreach (var b in m_boxes)
						{
							res.Append(b.m_whd.xyz, (b.m_pos ?? v4.Origin).xyz);
							if (b.m_col != null)
								res.Append(b.m_col);
						}
					});
				}
				base.WriteTo(res);
			});
		}
	}
	public class LdrChart : LdrBase<LdrChart>
	{
		public class LdrSeries
		{
			private Serialiser.Name m_name = new();
			private Serialiser.Colour m_colour = new();
			private string m_xaxis = string.Empty;
			private string m_yaxis = string.Empty;
			private Serialiser.Width m_width = new();
			private Serialiser.Dashed m_dashed = new();
			private Serialiser.Smooth m_smooth = new();
			private Serialiser.DataPoints m_data_points = new();

			/// <summary>Series name</summary>
			public LdrSeries name(Serialiser.Name name)
			{
				m_name = name;
				return this;
			}

			/// <summary>Series colour</summary>
			public LdrSeries colour(Serialiser.Colour colour)
			{
				m_colour = colour;
				return this;
			}

			/// <summary>X-axis expression (e.g. "C0", "CI")</summary>
			public LdrSeries xaxis(string expr)
			{
				m_xaxis = expr;
				return this;
			}

			/// <summary>Y-axis expression (e.g. "C1", "abs(C2 - C1)")</summary>
			public LdrSeries yaxis(string expr)
			{
				m_yaxis = expr;
				return this;
			}

			/// <summary>Line width</summary>
			public LdrSeries width(float w)
			{
				m_width = new(w);
				return this;
			}

			/// <summary>Dashed line pattern</summary>
			public LdrSeries dashed(v2 dash)
			{
				m_dashed = new Serialiser.Dashed(dash);
				return this;
			}

			/// <summary>Smooth the line</summary>
			public LdrSeries smooth(bool on = true)
			{
				m_smooth = new(on);
				return this;
			}

			/// <summary>Data point markers</summary>
			public LdrSeries data_points(float size, Colour32? colour = null, EPointStyle? style = null)
			{
				return data_points(new v2(size, size), colour, style);
			}
			public LdrSeries data_points(v2 size, Colour32? colour = null, EPointStyle? style = null)
			{
				m_data_points = new Serialiser.DataPoints(size, colour, style);
				return this;
			}

			// Write to 'out'
			public void WriteTo(IWriter res)
			{
				res.Write(EKeyword.Series, m_name, m_colour, () =>
				{
					if (m_xaxis.Length != 0)
						res.Write(EKeyword.XAxis, $"\"{m_xaxis}\"");
					if (m_yaxis.Length != 0)
						res.Write(EKeyword.YAxis, $"\"{m_yaxis}\"");
					res.Append(m_width, m_dashed, m_smooth, m_data_points);
				});
			}
		}
		private string? m_filepath = null;
		private int m_dim_columns = 0;
		private int m_dim_rows = 0;
		private readonly List<double> m_data = [];
		private readonly List<LdrSeries> m_series = [];

		/// <summary>Reference an external CSV data file (mutually exclusive with data)</summary>
		public LdrChart filepath(string filepath)
		{
			m_filepath = Path_.Canonicalise(filepath);
			return this;
		}

		/// <summary>Set the data dimensions (columns, and optionally rows)</summary>
		public LdrChart dim(int columns, int rows = 0)
		{
			m_dim_columns = columns;
			m_dim_rows = rows;
			return this;
		}

		/// <summary>Add data values to the chart</summary>
		public LdrChart data(params double[] values)
		{
			m_data.AddRange(values);
			return this;
		}

		/// <summary>Add data values to the chart</summary>
		public LdrChart data(IEnumerable<double> values)
		{
			m_data.AddRange(values);
			return this;
		}

		/// <summary>Add a series to the chart</summary>
		public LdrSeries Series(Serialiser.Name? name = null, Serialiser.Colour? colour = null)
		{
			var s = new LdrSeries();
			m_series.Add(s);
			return s.name(name ?? new()).colour(colour ?? new());
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Chart, m_name, m_colour, () =>
			{
				if (m_filepath != null)
				{
					res.Write(EKeyword.FilePath, $"\"{m_filepath}\"");
				}
				if (m_dim_columns != 0)
				{
					if (m_dim_rows != 0)
						res.Write(EKeyword.Dim, m_dim_columns, m_dim_rows);
					else
						res.Write(EKeyword.Dim, m_dim_columns);
				}
				if (m_data.Count != 0)
				{
					res.Write(EKeyword.Data, () =>
					{
						foreach (var value in m_data)
							res.Append(value);
					});
				}
				foreach (var series in m_series)
					series.WriteTo(res);

				base.WriteTo(res);
			});
		}
	}
	public class LdrCircle : LdrBase<LdrCircle>
	{
		// A single ellipse/circle. A circle object can contain several ellipses; each is written as its own
		// *Data block and rendered as its own strip within one model, separated from its neighbours by a
		// strip-cut. 'cx,cy' is an optional centre offset so ellipses can sit at independent locations.
		private struct Ellipse { public float dimx, dimy, cx, cy; }
		private readonly List<Ellipse> m_ellipses = [];
		private Serialiser.Facets m_facets = new();

		// Append a circle. Call repeatedly to build a multi-shape model.
		public LdrCircle circle(float r)
		{
			m_ellipses.Add(new Ellipse { dimx = r, dimy = r });
			return this;
		}
		public LdrCircle circle(float r, float cx, float cy)
		{
			m_ellipses.Add(new Ellipse { dimx = r, dimy = r, cx = cx, cy = cy });
			return this;
		}
		// Append an ellipse (independent x/y radii).
		public LdrCircle ellipse(float rx, float ry)
		{
			m_ellipses.Add(new Ellipse { dimx = rx, dimy = ry });
			return this;
		}
		public LdrCircle ellipse(float rx, float ry, float cx, float cy)
		{
			m_ellipses.Add(new Ellipse { dimx = rx, dimy = ry, cx = cx, cy = cy });
			return this;
		}
		public LdrCircle facets(int count)
		{
			m_facets = new(count);
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Circle, m_name, m_colour, () =>
			{
				// Each ellipse is one *Data block. The field count selects the form parsed back:
				// 1 = 'r', 2 = 'rx ry', 3 = 'r cx cy', 4 = 'rx ry cx cy'.
				foreach (var e in m_ellipses)
				{
					res.Write(EKeyword.Data, () =>
					{
						if (e.dimx == e.dimy)
							res.Append(e.dimx);
						else
							res.Append(e.dimx, e.dimy);
						if (e.cx != 0 || e.cy != 0)
							res.Append(e.cx, e.cy);
					});
				}
				res.Append(m_facets);
				base.WriteTo(res);
			});
		}
	}
	public class LdrCommands : LdrBase<LdrCommands>
	{
		private struct Cmd
		{
			public ECommandId m_id;
			public List<object> m_params;
		}
		private readonly List<Cmd> m_cmds = [];

		// Remove any previous objects from this source
		public LdrCommands clear()
		{
			m_cmds.Add(new Cmd{ m_id = ECommandId.Clear, m_params = [] });
			return this;
		}

		// Apply a transform to an object with the given name
		public LdrCommands object_transform(string obj_addr, m4x4 o2w)
		{
			m_cmds.Add(new Cmd{ m_id = ECommandId.ObjectToWorld, m_params = [obj_addr, o2w] });
			return this;
		}

		// Set the colour of an object
		public LdrCommands object_colour(string obj_addr, Colour32 colour)
		{
			m_cmds.Add(new Cmd{ m_id = ECommandId.ObjectColour, m_params = [obj_addr, colour] });
			return this;
		}

		// Trigger a frame render
		public LdrCommands render()
		{
			m_cmds.Add(new Cmd{ m_id = ECommandId.Render, m_params = [] });
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Commands, () =>
			{
				foreach (var cmd in m_cmds)
				{
					res.Write(EKeyword.Data, () =>
					{
						res.Append(cmd.m_id);
						foreach (var p in cmd.m_params)
						{
							if (p is bool bool_) { res.Append(bool_); continue; }
							if (p is int int_) { res.Append(int_); continue; }
							if (p is float float_) { res.Append(float_); continue; }
							if (p is string str_) { res.Append(new Serialiser.StringWithLength(str_)); continue; }
							if (p is Colour32 col_) { res.Append(col_); continue; }
							if (p is v2 v2_) { res.Append(v2_); continue; }
							if (p is v4 v4_) { res.Append(v4_); continue; }
							if (p is m4x4 m4_) { res.Append(m4_); continue; }
							throw new InvalidOperationException($"Unsupported command parameter type: {p.GetType()}");
						}
					});
				}
			});
		}
	}
	public class LdrCone : LdrBase<LdrCone>
	{
		private v2 m_distance = new(0f, 1f);
		private Serialiser.Scale2 m_scale = new();
		private float m_angle = 45.0f;

		// Height/Radius
		public LdrCone angle(float solid_angle_deg)
		{
			m_angle = solid_angle_deg;
			return this;
		}
		public LdrCone height(float height)
		{
			m_distance = new v2(m_distance.x, m_distance.x + height);
			return this;
		}
		public LdrCone dist(float dist0, float dist1)
		{
			m_distance = new v2(dist0, dist1);
			return this;
		}

		// Scale
		public LdrCone scale(Serialiser.Scale2 scale)
		{
			m_scale = scale;
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Cone, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, m_angle, m_distance.x, m_distance.y);
				res.Append(m_scale);
				base.WriteTo(res);
			});
		}
	}
	public class LdrConvexHull : LdrBase<LdrConvexHull>
	{
		private readonly List<v4> m_verts = [];
		private Serialiser.GenerateNormals m_gen_normals = new();

		public LdrConvexHull vert(v4 v)
		{
			m_verts.Add(v);
			return this;
		}
		public LdrConvexHull vert(float x, float y, float z)
		{
			return vert(new v4(x, y, z, 1));
		}
		public LdrConvexHull verts(IEnumerable<v4> pts)
		{
			m_verts.AddRange(pts);
			return this;
		}
		public LdrConvexHull generate_normals(float smoothing_angle)
		{
			m_gen_normals = new(smoothing_angle);
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.ConvexHull, m_name, m_colour, () =>
			{
				if (m_verts.Count != 0)
				{
					res.Write(EKeyword.Data, () =>
					{
						foreach (var v in m_verts)
							res.Append(v.xyz);
					});
				}
				res.Append(m_gen_normals);
				base.WriteTo(res);
			});
		}
	}
	public class LdrCoordFrame : LdrBase<LdrCoordFrame>
	{
		private Serialiser.Scale m_scale = new();
		private Serialiser.LeftHanded m_lh = new();
		private Serialiser.Width m_width = new();

		// Scale size
		public new LdrCoordFrame scale(float s)
		{
			m_scale = s;
			return this;
		}

		// Left handed axis
		public LdrCoordFrame left_handed(bool lh = true)
		{
			m_lh = new(lh);
			return this;
		}

		// Width
		public LdrCoordFrame width(float w)
		{
			m_width = new(w);
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.CoordFrame, m_name, m_colour, () =>
			{
				res.Append(m_scale, m_lh);
				res.Append(m_width);
				base.WriteTo(res);
			});
		}
	}
	public class LdrCylinder : LdrBase<LdrCylinder>
	{
		private float m_height = 1.0f;
		private v2 m_radius = new(0.5f);
		private Serialiser.Scale2 m_scale = new();
		private Serialiser.Facets m_facets = new();
		private bool m_endcaps = false;
		private int? m_endcap_layers;

		public LdrCylinder cylinder(float height, float radius)
		{
			return cylinder(height, radius, radius);
		}
		public LdrCylinder cylinder(float height, float radius_base, float radius_tip)
		{
			m_radius = new v2(radius_base, radius_tip);
			m_height = height;
			return this;
		}
		public LdrCylinder facets(int layers, int wedges)
		{
			m_facets = new(layers, wedges);
			return this;
		}
		public LdrCylinder scale(v2 scale)
		{
			m_scale = new(scale);
			return this;
		}
		public LdrCylinder end_caps(int? layers = null)
		{
			m_endcaps = true;
			m_endcap_layers = layers;
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Cylinder, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, m_height, m_radius.x, m_radius.y);
				res.Append(m_facets);
				res.Append(m_scale);
				if (m_endcaps) res.Write(EKeyword.EndCaps, m_endcap_layers);
				base.WriteTo(res);
			});
		}
	}
	public class LdrEquation : LdrBase<LdrEquation>
	{
		private string m_equation = string.Empty;
		private int m_resolution = 0;
		private readonly List<(string name, float value)> m_params = [];
		private float? m_weight = null;

		public LdrEquation equation(string eq)
		{
			m_equation = eq;
			return this;
		}
		public LdrEquation resolution(int res)
		{
			m_resolution = res;
			return this;
		}
		public LdrEquation param(string name, float value)
		{
			m_params.Add((name, value));
			return this;
		}
		public LdrEquation weight(float w)
		{
			m_weight = w;
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Equation, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, $"\"{m_equation}\"");
				if (m_resolution != 0)
					res.Write(EKeyword.Resolution, m_resolution);
				foreach (var p in m_params)
					res.Write(EKeyword.Param, p.name, p.value);
				if (m_weight is float w)
					res.Write(EKeyword.Weight, w);
				base.WriteTo(res);
			});
		}
	}
	public class LdrFrustum : LdrBase<LdrFrustum>
	{
		private v2 m_wh = new(1f, 1f);
		private v2 m_nf = new(0.1f, 2f);
		private float m_fovY = Math_.TauBy4F;
		private float m_aspect = 1f;
		private bool m_ortho = false;

		// Orthographic
		public LdrFrustum ortho(bool ortho = true)
		{
			m_ortho = ortho;
			return this;
		}

		// Near/Far
		public LdrFrustum nf(float n, float f)
		{
			m_nf = new v2(n, f);
			return this;
		}
		public LdrFrustum nf(v2 nf_)
		{
			return nf(nf_.x, nf_.y);
		}

		// Frustum dimensions
		public LdrFrustum wh(float w, float h)
		{
			m_wh = new v2(w, h);
			m_fovY = 0;
			m_aspect = 0;
			return this;
		}
		public LdrFrustum wh(v2 sz)
		{
			return wh(sz.x, sz.y);
		}

		// Frustum angles
		public LdrFrustum fov(float fovY, float aspect)
		{
			m_ortho = false;
			m_wh = v2.Zero;
			m_fovY = fovY;
			m_aspect = aspect;
			return this;
		}

		//// From maths frustum
		//public LdrFrustum frustum(Frustum const& f)
		//{
		//	return nf(0, f.zfar()).fov(f.fovY(), f.aspect());
		//}

		// From projection matrix
		public LdrFrustum proj(m4x4 c2s)
		{
			if (c2s.w.w == 1) // If orthographic
			{
				var rh = -Math_.Sign(c2s.z.z);
				var zn = Math_.Div(c2s.w.z, c2s.z.z, 0.0f);
				var zf = Math_.Div(zn * (c2s.w.z - rh), c2s.w.z, 1.0f);
				var w = 2.0f / c2s.x.x;
				var h = 2.0f / c2s.y.y;
				return ortho(true).nf(zn, zf).wh(w,h);
			}
			else // Otherwise perspective
			{
				var rh = -Math_.Sign(c2s.z.w);
				var zn = rh * c2s.w.z / c2s.z.z;
				var zf = Math_.Div(zn * c2s.z.z, (rh + c2s.z.z), zn * 1000.0f);
				var w = 2.0f * zn / c2s.x.x;
				var h = 2.0f * zn / c2s.y.y;
				return ortho(false).nf(zn, zf).wh(w, h);
			}
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			if (m_ortho)
			{
				res.Write(EKeyword.Box, m_name, m_colour, () =>
				{
					res.Write(EKeyword.Data, m_wh.x, m_wh.y, m_nf.y - m_nf.x);
					res.Append(new Serialiser.O2W(new v4(0, 0, -0.5f * (float)(m_nf.x + m_nf.y), 1)));
					base.WriteTo(res);
				});
			}
			else if (m_wh != v2.Zero)
			{
				res.Write(EKeyword.FrustumWH, m_name, m_colour, () =>
				{
					res.Write(EKeyword.Data, m_wh.x, m_wh.y, m_nf.x, m_nf.y);
					base.WriteTo(res);
				});
			}
			else
			{
				res.Write(EKeyword.FrustumFA, m_name, m_colour, () =>
				{
					res.Write(EKeyword.Data, Math_.RadiansToDegrees(m_fovY), m_aspect, m_nf.x, m_nf.y);
					base.WriteTo(res);
				});
			}
		}

	}
	public class LdrGrid : LdrBase<LdrGrid>
	{
		private v2 m_wh = new(1f, 1f);
		private int m_div_w = 0;
		private int m_div_h = 0;
		private Serialiser.Width m_width = new();
		private Serialiser.Dashed m_dashed = new();

		public LdrGrid wh(float w, float h)
		{
			m_wh = new v2(w, h);
			return this;
		}
		public LdrGrid divisions(int w, int h)
		{
			m_div_w = w;
			m_div_h = h;
			return this;
		}
		public LdrGrid width(float w)
		{
			m_width = new(w);
			return this;
		}
		public LdrGrid dashed(v2 dash)
		{
			m_dashed = new Serialiser.Dashed(dash);
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Grid, m_name, m_colour, () =>
			{
				if (m_div_w != 0 && m_div_h != 0)
					res.Write(EKeyword.Data, m_wh.x, m_wh.y, m_div_w, m_div_h);
				else
					res.Write(EKeyword.Data, m_wh);
				res.Append(m_width, m_dashed);
				base.WriteTo(res);
			});
		}
	}
	public class LdrGroup : LdrBase<LdrGroup>
	{
		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Group, m_name, m_colour, () =>
			{
				base.WriteTo(res);
			});
		}
	}
	public class LdrInstance : LdrBase<LdrInstance>
	{
		private string m_address = string.Empty;
		private LdrAnimation? m_anim = null;
		private LdrMontage? m_montage = null;

		/// <summary>Set the object address that this is an instance of</summary>
		public LdrInstance inst(string address)
		{
			m_address = address;
			return this;
		}

		/// <summary>Add animation to the instance (mutually exclusive with montage)</summary>
		public LdrAnimation anim()
		{
			if (m_montage != null) throw new InvalidOperationException("Cannot use both *Animation and *Montage on the same *Instance");
			m_anim ??= new();
			return m_anim;
		}
		public LdrInstance anim(Action<LdrAnimation> a)
		{
			a(anim());
			return this;
		}

		/// <summary>Add a montage to the instance (mutually exclusive with animation)</summary>
		public LdrMontage montage()
		{
			if (m_anim != null) throw new InvalidOperationException("Cannot use both *Animation and *Montage on the same *Instance");
			m_montage ??= new();
			return m_montage;
		}
		public LdrInstance montage(Action<LdrMontage> a)
		{
			a(montage());
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Instance, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, m_address);
				m_anim?.WriteTo(res);
				m_montage?.WriteTo(res);
				base.WriteTo(res);
			});
		}
	}
	public class LdrLightSource : LdrBase<LdrLightSource>
	{
		private string m_style = "Point";
		private Colour32? m_diffuse = null;
		private Colour32? m_specular = null;
		private float? m_specular_power = null;
		private float? m_intensity = null;
		private v2? m_range = null;
		private v2? m_cone = null;
		private float? m_cast_shadow = null;

		public LdrLightSource style(string style)
		{
			m_style = style;
			return this;
		}
		public LdrLightSource diffuse(Colour32 col)
		{
			m_diffuse = col;
			return this;
		}
		public LdrLightSource specular(Colour32 col, float power)
		{
			m_specular = col;
			m_specular_power = power;
			return this;
		}
		public LdrLightSource intensity(float intensity)
		{
			m_intensity = intensity;
			return this;
		}
		public LdrLightSource range(float range, float falloff)
		{
			m_range = new v2(range, falloff);
			return this;
		}
		public LdrLightSource cone(float inner, float outer)
		{
			m_cone = new v2(inner, outer);
			return this;
		}
		public LdrLightSource cast_shadow(float strength)
		{
			m_cast_shadow = strength;
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.LightSource, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Style, m_style);
				if (m_diffuse is Colour32 d) res.Write(EKeyword.Diffuse, d);
				if (m_specular is Colour32 s && m_specular_power is float p) res.Write(EKeyword.Specular, s, p);
				if (m_intensity is float i) res.Write(EKeyword.Intensity, i);
				if (m_range is v2 r) res.Write(EKeyword.Range, r);
				if (m_cone is v2 c) res.Write(EKeyword.Cone, c);
				if (m_cast_shadow is float cs) res.Write(EKeyword.CastShadow, cs);
				base.WriteTo(res);
			});
		}
	}
	public class LdrLine : LdrBase<LdrLine>
	{
		private class Pt { public v4 a; public Colour32 col; };
		private class Ln { public v4 a, b; public Colour32 col; };
		private class Block
		{
			public readonly List<Ln> m_lines = [];
			public readonly List<Pt> m_strip = [];
			public Serialiser.LineStyle m_style = new();
			public Serialiser.Smooth m_smooth = new();
			public Serialiser.Width m_width = new();
			public Serialiser.Dashed m_dashed = new();
			public Serialiser.ArrowHeads m_arrow = new();
			public Serialiser.DataPoints m_data_points = new();
			public Serialiser.PerItemColour m_per_item_colour = new();
			public static implicit operator bool(Block? b) => b != null && (b.m_lines.Count > 0 || b.m_strip.Count > 0);
		}

		private readonly List<Block> m_blocks = [];
		private Block m_current = new();

		public LdrLine style(ELineStyle sty)
		{
			m_current.m_style = new(sty);
			return this;
		}
		public LdrLine per_item_colour(bool on = true)
		{
			m_current.m_per_item_colour = new(on);
			return this;
		}
		public LdrLine smooth(bool smooth = true)
		{
			m_current.m_smooth = new(smooth);
			return this;
		}
		public LdrLine width(double w)
		{
			m_current.m_width = new((float)w);
			return this;
		}
		public LdrLine data_points(float size, Colour32? colour = null, EPointStyle? style = null)
		{
			return data_points(new v2(size, size), colour, style);
		}
		public LdrLine data_points(v2 size, Colour32? colour = null, EPointStyle? style = null)
		{
			m_current.m_data_points = new Serialiser.DataPoints(size, colour, style);
			return this;
		}
		public LdrLine dashed(v2 dash)
		{
			m_current.m_dashed = new Serialiser.Dashed(dash);
			return this;
		}
		public LdrLine arrow(EArrowType style = EArrowType.Fwd, float size = 10f)
		{
			m_current.m_arrow = new Serialiser.ArrowHeads(style, size);
			return this;
		}

		// Lines
		public LdrLine line(v4 a, v4 b, Colour32? colour = null)
		{
			if (!m_current.m_style) m_current.m_style = new(ELineStyle.LineSegments);
			m_current.m_lines.Add(new Ln{ a = a, b = b, col = colour ?? Colour32.White });
			if (colour != null) m_current.m_per_item_colour.m_per_item_colour = true;
			m_current.m_strip.Clear();
			return this;
		}
		public LdrLine line(v3 a, v3 b, Colour32? colour = null)
		{
			return line(a.w1, b.w1, colour);
		}
		public LdrLine lines(Span<v4> verts, Span<int> indices)
		{
			Debug.Assert((indices.Length % 2) == 0);
			for (var i = 0; i < indices.Length; i += 2)
				line(verts[indices[i+0]], verts[indices[i+1]]);

			return this;
		}
		public LdrLine lines(IEnumerable<v4> verts)
		{
			for (var iter = verts.GetEnumerator();;)
			{
				if (!iter.MoveNext()) break;
				var a = iter.Current;
				if (!iter.MoveNext()) break;
				var b = iter.Current;
				line(a, b);
			}
			return this;
		}

		// Line strip
		public LdrLine strip(v4 start, Colour32? colour = null)
		{
			if (!m_current.m_style) m_current.m_style = new(ELineStyle.LineStrip);
			m_current.m_strip.Add(new Pt { a = start, col = colour ?? Colour32.White });
			if (colour != null) m_current.m_per_item_colour.m_per_item_colour = true;
			m_current.m_lines.Clear();
			return this;
		}
		public LdrLine strip(v3 start, Colour32? colour = null)
		{
			return strip(start.w1, colour);
		}
		public LdrLine line_to(v4 pt, Colour32? colour = null)
		{
			if (m_current.m_strip.Count == 0) strip(pt, colour);
			return strip(pt, colour);
		}
		public LdrLine line_to(v3 pt, Colour32? colour = null)
		{
			return line_to(pt.w1, colour);
		}

		public LdrLine new_block()
		{
			m_blocks.Add(m_current);
			m_current = new();
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Line, m_name, m_colour, () =>
			{
				void WriteBlock(Block block)
				{
					res.Append(block.m_style, block.m_smooth, block.m_width, block.m_dashed, block.m_arrow, block.m_data_points, block.m_per_item_colour);
					res.Write(EKeyword.Data, () =>
					{
						foreach (var line in block.m_lines)
						{
							res.Append(line.a.xyz, line.b.xyz);
							if (block.m_per_item_colour)
								res.Append(line.col);
						}
						foreach (var pt in block.m_strip)
						{
							res.Append(pt.a.xyz);
							if (block.m_per_item_colour)
								res.Append(pt.col);
						}
					});
				}

				foreach (var block in m_blocks)
					WriteBlock(block);
				if (m_current)
					WriteBlock(m_current);

				base.WriteTo(res);
			});
		}
	}
	public class LdrLineBox : LdrBase<LdrLineBox>
	{
		private v4 m_dim = new(1f);
		private Serialiser.Width m_width = new();
		private Serialiser.Dashed m_dashed = new();

		public LdrLineBox dim(float d)
		{
			return dim(d, d, d);
		}
		public LdrLineBox dim(float w, float h, float d)
		{
			m_dim = new v4(w, h, d, 0);
			return this;
		}
		public LdrLineBox dim(v4 dim)
		{
			m_dim = dim;
			return this;
		}
		public LdrLineBox width(float w)
		{
			m_width = new(w);
			return this;
		}
		public LdrLineBox dashed(v2 dash)
		{
			m_dashed = new Serialiser.Dashed(dash);
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.LineBox, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, m_dim.xyz);
				res.Append(m_width, m_dashed);
				base.WriteTo(res);
			});
		}
	}
	public class LdrMesh : LdrBase<LdrMesh>
	{
		private readonly List<v4> m_verts = [];
		private readonly List<v4> m_normals = [];
		private readonly List<Colour32> m_colours = [];
		private readonly List<v2> m_tex_coords = [];
		private readonly List<int> m_faces = [];
		private readonly List<int> m_lines = [];
		private readonly List<int> m_tetras = [];
		private Serialiser.GenerateNormals m_gen_normals = new();
		private LdrTexture m_tex = new();

		public LdrMesh vert(v4 v)
		{
			m_verts.Add(v);
			return this;
		}
		public LdrMesh vert(float x, float y, float z)
		{
			return vert(new v4(x, y, z, 1));
		}
		public LdrMesh verts(IEnumerable<v4> pts)
		{
			m_verts.AddRange(pts);
			return this;
		}
		public LdrMesh normal(v4 n)
		{
			m_normals.Add(n);
			return this;
		}
		public LdrMesh normals(IEnumerable<v4> norms)
		{
			m_normals.AddRange(norms);
			return this;
		}
		public LdrMesh colour(Colour32 c)
		{
			m_colours.Add(c);
			return this;
		}
		public LdrMesh colours(IEnumerable<Colour32> cols)
		{
			m_colours.AddRange(cols);
			return this;
		}
		public LdrMesh tex_coord(v2 uv)
		{
			m_tex_coords.Add(uv);
			return this;
		}
		public LdrMesh tex_coords(IEnumerable<v2> uvs)
		{
			m_tex_coords.AddRange(uvs);
			return this;
		}
		public LdrMesh face(int i0, int i1, int i2)
		{
			m_faces.Add(i0);
			m_faces.Add(i1);
			m_faces.Add(i2);
			return this;
		}
		public LdrMesh faces(IEnumerable<int> indices)
		{
			m_faces.AddRange(indices);
			return this;
		}
		public LdrMesh line(int i0, int i1)
		{
			m_lines.Add(i0);
			m_lines.Add(i1);
			return this;
		}
		public LdrMesh lines(IEnumerable<int> indices)
		{
			m_lines.AddRange(indices);
			return this;
		}
		public LdrMesh tetra(int i0, int i1, int i2, int i3)
		{
			m_tetras.Add(i0);
			m_tetras.Add(i1);
			m_tetras.Add(i2);
			m_tetras.Add(i3);
			return this;
		}
		public LdrMesh tetras(IEnumerable<int> indices)
		{
			m_tetras.AddRange(indices);
			return this;
		}
		public LdrMesh generate_normals(float smoothing_angle)
		{
			m_gen_normals = new(smoothing_angle);
			return this;
		}
		public LdrTexture texture()
		{
			return m_tex;
		}
		public LdrMesh texture(Action<LdrTexture> a)
		{
			a(texture());
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Mesh, m_name, m_colour, () =>
			{
				if (m_verts.Count != 0)
				{
					res.Write(EKeyword.Verts, () =>
					{
						foreach (var v in m_verts)
							res.Append(v.xyz);
					});
				}
				if (m_normals.Count != 0)
				{
					res.Write(EKeyword.Normals, () =>
					{
						foreach (var n in m_normals)
							res.Append(n.xyz);
					});
				}
				if (m_colours.Count != 0)
				{
					res.Write(EKeyword.Colours, () =>
					{
						foreach (var c in m_colours)
							res.Append(c);
					});
				}
				if (m_tex_coords.Count != 0)
				{
					res.Write(EKeyword.TexCoords, () =>
					{
						foreach (var uv in m_tex_coords)
							res.Append(uv);
					});
				}
				if (m_faces.Count != 0)
				{
					var (kw, wide) = SelectIndexKeyword(m_faces, EKeyword.Faces, EKeyword.Faces32);
					res.Write(kw, () => AppendIndices(res, m_faces, wide));
				}
				if (m_lines.Count != 0)
				{
					var (kw, wide) = SelectIndexKeyword(m_lines, EKeyword.Lines, EKeyword.Lines32);
					res.Write(kw, () => AppendIndices(res, m_lines, wide));
				}
				if (m_tetras.Count != 0)
				{
					var (kw, wide) = SelectIndexKeyword(m_tetras, EKeyword.Tetra, EKeyword.Tetra32);
					res.Write(kw, () => AppendIndices(res, m_tetras, wide));
				}
				res.Append(m_gen_normals);
				m_tex.WriteTo(res);
				base.WriteTo(res);
			});
		}

		// Validate that all indices are non-negative and pick the narrow (uint16) or wide (uint32)
		// keyword based on the maximum index value. Throws if any index is negative.
		private static (EKeyword kw, bool wide) SelectIndexKeyword(List<int> indices, EKeyword narrow_kw, EKeyword wide_kw)
		{
			int max_idx = 0;
			foreach (var i in indices)
			{
				if (i < 0)
					throw new ArgumentException("LdrMesh: negative index values are not supported");
				if (i > max_idx)
					max_idx = i;
			}
			bool wide = max_idx > ushort.MaxValue;
			return (wide ? wide_kw : narrow_kw, wide);
		}

		// Emit a list of mesh indices through the supplied writer. For BinaryWriter, indices are
		// written as fixed-width 2- or 4-byte unsigned integers matching the keyword's declared
		// width. For text writers, indices are emitted as decimal integers regardless of width.
		private static void AppendIndices(IWriter res, List<int> indices, bool wide)
		{
			if (res is BinaryWriter)
			{
				if (wide) foreach (var i in indices) res.Append((uint)i);
				else      foreach (var i in indices) res.Append((ushort)i);
			}
			else
			{
				foreach (var i in indices) res.Append(i);
			}
		}
	}
	public class LdrModel : LdrBase<LdrModel>
	{
		private string m_filepath = string.Empty;
		private LdrAnimation? m_anim = null;
		private LdrMontage? m_montage = null;
		private bool m_no_materials = false;

		/// <summary>Model filepath</summary>
		public LdrModel filepath(string filepath)
		{
			m_filepath = Path_.Canonicalise(filepath);
			return this;
		}

		/// <summary>Add animation to the model (mutually exclusive with montage)</summary>
		public LdrAnimation anim()
		{
			if (m_montage != null) throw new InvalidOperationException("Cannot use both *Animation and *Montage on the same *Model");
			m_anim ??= new();
			return m_anim;
		}
		public LdrModel anim(Action<LdrAnimation> a)
		{
			a(anim());
			return this;
		}

		/// <summary>Add a montage to the model (mutually exclusive with animation)</summary>
		public LdrMontage montage()
		{
			if (m_anim != null) throw new InvalidOperationException("Cannot use both *Animation and *Montage on the same *Model");
			m_montage ??= new();
			return m_montage;
		}
		public LdrModel montage(Action<LdrMontage> a)
		{
			a(montage());
			return this;
		}

		/// <summary>Don't load materials from the model</summary>
		public LdrModel no_materials(bool on = true)
		{
			m_no_materials = on;
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Model, m_name, m_colour, () =>
			{
				res.Write(EKeyword.FilePath, $"\"{m_filepath}\"");
				m_anim?.WriteTo(res);
				m_montage?.WriteTo(res);
				if (m_no_materials) res.Write(EKeyword.NoMaterials);
				base.WriteTo(res);
			});
		}
	}
	public class LdrPie : LdrBase<LdrPie>
	{
		// A single pie/wedge. A pie object can contain several wedges; each is written as its own *Data
		// block and rendered as its own strip within one model, separated from its neighbours by a
		// strip-cut. 'cx,cy' is an optional centre offset so wedges can sit at independent locations.
		private struct Wedge { public float ang0, ang1, inner_radius, outer_radius, cx, cy; }
		private readonly List<Wedge> m_wedges = [];
		private Serialiser.Facets m_facets = new();
		private Serialiser.Scale2 m_scale = new();

		// Set the first wedge of the pie, creating it if necessary. Convenience for the common
		// single-wedge case; for multiple wedges use 'wedge'.
		public LdrPie pie(float angle0, float angle1, float inner_radius, float outer_radius)
		{
			if (m_wedges.Count == 0) m_wedges.Add(new Wedge());
			m_wedges[0] = new Wedge { ang0 = angle0, ang1 = angle1, inner_radius = inner_radius, outer_radius = outer_radius };
			return this;
		}

		// Append a complete wedge. Call repeatedly to build a multi-wedge pie.
		public LdrPie wedge(float angle0, float angle1, float inner_radius, float outer_radius)
		{
			m_wedges.Add(new Wedge { ang0 = angle0, ang1 = angle1, inner_radius = inner_radius, outer_radius = outer_radius });
			return this;
		}
		public LdrPie wedge(float angle0, float angle1, float inner_radius, float outer_radius, float cx, float cy)
		{
			m_wedges.Add(new Wedge { ang0 = angle0, ang1 = angle1, inner_radius = inner_radius, outer_radius = outer_radius, cx = cx, cy = cy });
			return this;
		}
		public LdrPie facets(int count)
		{
			m_facets = new(count);
			return this;
		}
		public LdrPie scale(Serialiser.Scale2 s)
		{
			m_scale = s;
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Pie, m_name, m_colour, () =>
			{
				foreach (var w in m_wedges)
				{
					res.Write(EKeyword.Data, () =>
					{
						res.Append(w.ang0, w.ang1, w.inner_radius, w.outer_radius);
						if (w.cx != 0 || w.cy != 0)
							res.Append(w.cx, w.cy);
					});
				}
				res.Append(m_facets, m_scale);
				base.WriteTo(res);
			});
		}
	}
	public class LdrPlane : LdrBase<LdrPlane>
	{
		private v4 m_position = v4.Origin;
		private v4 m_direction = v4.ZAxis;
		private v2 m_wh = new(1,1);
		private LdrTexture m_tex = new();

		public LdrPlane plane(v4 p)
		{
			pos((p.xyz * -p.w).w1);
			ori(Math_.Normalise(p.xyz.w0), EAxisId.PosZ);
			return this;
		}
		public LdrPlane wh(float width, float height)
		{
			m_wh = new(width, height);
			return this;
		}
		public LdrPlane wh(v2 wh)
		{
			m_wh = wh;
			return this;
		}

		public LdrTexture texture()
		{
			return m_tex;
		}
		public LdrPlane texture(Action<LdrTexture> a)
		{
			a(texture());
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Plane, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, m_wh);
				m_tex.WriteTo(res);
				base.WriteTo(res);
			});
		}
	}
	public class LdrPoint : LdrBase<LdrPoint>
	{
		private class Pt { public v4 pt; public Colour32 col; }
		private readonly List<Pt> m_points = [];
		private Serialiser.Size2 m_size = new();
		private Serialiser.Depth m_depth = new();
		private Serialiser.PointStyle m_style = new();
		private Serialiser.PerItemColour m_per_item_colour = new();

		public LdrPoint style(EPointStyle s)
		{
			m_style = new(s);
			return this;
		}

		// Points
		public LdrPoint pt(v4 point, Colour32? colour = null)
		{
			m_points.Add(new Pt { pt = point, col = colour ?? Colour32.White });
			if (colour != null) m_per_item_colour.m_per_item_colour = true;
			return this;
		}
		public LdrPoint pt(v3 point, Colour32? colour = null)
		{
			return pt(point.w1, colour);
		}

		// Point size (in pixels if depth == false, in world space if depth == true)
		public LdrPoint size(float s)
		{
			m_size = new v2(s);
			return this;
		}
		public LdrPoint size(v2 s)
		{
			m_size = s;
			return this;
		}

		// Points have depth
		public LdrPoint depth(bool d = true)
		{
			m_depth = new(d);
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Point, m_name, m_colour, () =>
			{
				res.Append(m_style);
				res.Append(m_size, m_depth, m_per_item_colour);
				res.Write(EKeyword.Data, () =>
				{
					foreach (var point in m_points)
					{
						res.Append(point.pt.xyz);
						if (m_per_item_colour.m_per_item_colour)
							res.Append(point.col);
					}
				});
				base.WriteTo(res);
			});
		}
	}
	public class LdrPolygon : LdrBase<LdrPolygon>
	{
		private class Pt { public v2 pt; public Colour32 col; }
		// A single polygon, written as its own *Data block. A polygon object can contain several polygons;
		// each is rendered within one model (concatenated triangle lists when solid, or separate closed
		// line-strips joined by strip-cuts when wireframe).
		private class Poly { public List<Pt> m_points = []; }
		private readonly List<Poly> m_polys = [];
		private Serialiser.PerItemColour m_per_item_colour = new();

		// Start a new polygon. Subsequent pt() calls add points to this polygon.
		public LdrPolygon poly()
		{
			m_polys.Add(new Poly());
			return this;
		}
		// Add a point to the current polygon, starting one if none exists yet.
		public LdrPolygon pt(v2 point, Colour32? colour = null)
		{
			if (m_polys.Count == 0) m_polys.Add(new Poly());
			m_polys[m_polys.Count - 1].m_points.Add(new Pt { pt = point, col = colour ?? Colour32.White });
			if (colour != null) m_per_item_colour.m_per_item_colour = true;
			return this;
		}
		public LdrPolygon pt(float x, float y, Colour32? colour = null)
		{
			return pt(new v2(x, y), colour);
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Polygon, m_name, m_colour, () =>
			{
				res.Append(m_per_item_colour);
				foreach (var poly in m_polys)
				{
					res.Write(EKeyword.Data, () =>
					{
						foreach (var p in poly.m_points)
						{
							res.Append(p.pt);
							if (m_per_item_colour.m_per_item_colour)
								res.Append(p.col);
						}
					});
				}
				base.WriteTo(res);
			});
		}
	}
	public class LdrQuad : LdrBase<LdrQuad>
	{
		private struct Qd { public v4 a, b, c, d; public Colour32 col_a, col_b, col_c, col_d; }
		private readonly List<Qd> m_quads = [];
		private Serialiser.PerItemColour m_per_item_colour = new();
		private LdrTexture m_tex = new();

		public LdrQuad quad(v4 a, v4 b, v4 c, v4 d, Colour32? col_a = null, Colour32? col_b = null, Colour32? col_c = null, Colour32? col_d = null)
		{
			m_quads.Add(new Qd
			{
				a = a, b = b, c = c, d = d,
				col_a = col_a ?? Colour32.White,
				col_b = col_b ?? Colour32.White,
				col_c = col_c ?? Colour32.White,
				col_d = col_d ?? Colour32.White,
			});
			if (col_a != null) m_per_item_colour.m_per_item_colour = true;
			return this;
		}
		public LdrTexture texture()
		{
			return m_tex;
		}
		public LdrQuad texture(Action<LdrTexture> a)
		{
			a(texture());
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Quad, m_name, m_colour, () =>
			{
				res.Append(m_per_item_colour);
				res.Write(EKeyword.Data, () =>
				{
					foreach (var q in m_quads)
					{
						res.Append(q.a.xyz, q.b.xyz, q.c.xyz, q.d.xyz);
						if (m_per_item_colour.m_per_item_colour)
							res.Append(q.col_a, q.col_b, q.col_c, q.col_d);
					}
				});
				m_tex.WriteTo(res);
				base.WriteTo(res);
			});
		}
	}
	public class LdrRect : LdrBase<LdrRect>
	{
		// A single rectangle. A rect object can contain several rectangles; each is written as its own
		// *Data block and rendered as its own strip within one model, separated from its neighbours by a
		// strip-cut. 'w,h' are full width/height. 'cx,cy' is an optional centre offset so rectangles can
		// sit at independent locations. The corner radius is shared by all rectangles.
		private struct Rectangle { public float w, h, cx, cy; }
		private readonly List<Rectangle> m_rects = [];
		private Serialiser.CornerRadius m_corner_radius = new();
		private Serialiser.Facets m_facets = new();
		private LdrTexture m_tex = new();

		// Append a rectangle. Call repeatedly to build a multi-shape model.
		public LdrRect rect(float w)
		{
			m_rects.Add(new Rectangle { w = w, h = w });
			return this;
		}
		public LdrRect rect(float w, float h)
		{
			m_rects.Add(new Rectangle { w = w, h = h });
			return this;
		}
		public LdrRect rect(float w, float h, float cx, float cy)
		{
			m_rects.Add(new Rectangle { w = w, h = h, cx = cx, cy = cy });
			return this;
		}
		public LdrRect corner_radius(double r)
		{
			m_corner_radius = new((float)r);
			return this;
		}
		public LdrRect facets(int count)
		{
			m_facets = new(count);
			return this;
		}
		public LdrTexture texture()
		{
			return m_tex;
		}
		public LdrRect texture(Action<LdrTexture> a)
		{
			a(texture());
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Rect, m_name, m_colour, () =>
			{
				// Each rectangle is one *Data block. The field count selects the form parsed back:
				// 1 = 'w', 2 = 'w h', 3 = 'w cx cy', 4 = 'w h cx cy'.
				foreach (var r in m_rects)
				{
					res.Write(EKeyword.Data, () =>
					{
						if (r.w == r.h)
							res.Append(r.w);
						else
							res.Append(r.w, r.h);
						if (r.cx != 0 || r.cy != 0)
							res.Append(r.cx, r.cy);
					});
				}
				res.Append(m_corner_radius, m_facets);
				m_tex.WriteTo(res);
				base.WriteTo(res);
			});
		}
	}
	public class LdrRibbon : LdrBase<LdrRibbon>
	{
		private class Pt { public v4 pt; public Colour32 col; }
		private readonly List<Pt> m_points = [];
		private Serialiser.PerItemColour m_per_item_colour = new();
		private Serialiser.Width m_width = new();
		private Serialiser.Smooth m_smooth = new();
		private LdrTexture m_tex = new();

		public LdrRibbon pt(v4 point, Colour32? colour = null)
		{
			m_points.Add(new Pt { pt = point, col = colour ?? Colour32.White });
			if (colour != null) m_per_item_colour.m_per_item_colour = true;
			return this;
		}
		public LdrRibbon pt(v3 point, Colour32? colour = null)
		{
			return pt(point.w1, colour);
		}
		public LdrRibbon width(float w)
		{
			m_width = new(w);
			return this;
		}
		public LdrRibbon smooth(bool on = true)
		{
			m_smooth = new(on);
			return this;
		}
		public LdrTexture texture()
		{
			return m_tex;
		}
		public LdrRibbon texture(Action<LdrTexture> a)
		{
			a(texture());
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Ribbon, m_name, m_colour, () =>
			{
				res.Append(m_per_item_colour);
				res.Write(EKeyword.Data, () =>
				{
					foreach (var p in m_points)
					{
						res.Append(p.pt.xyz);
						if (m_per_item_colour.m_per_item_colour)
							res.Append(p.col);
					}
				});
				res.Append(m_width, m_smooth);
				m_tex.WriteTo(res);
				base.WriteTo(res);
			});
		}
	}
	public class LdrSphere : LdrBase<LdrSphere>
	{
		private class SphereData
		{
			public v4 m_radius;
			public v4? m_pos;
			public Colour32? m_col;
		}
		private readonly List<SphereData> m_spheres = [];
		private Serialiser.Facets m_facets = new();

		// Radius
		public LdrSphere sphere(v4 radius, v4? pos = null, Colour32? col = null)
		{
			m_spheres.Add(new SphereData{ m_radius = radius, m_pos = pos, m_col = col });
			return this;
		}
		public LdrSphere sphere(float rx, float ry, float rz, v4? pos = null, Colour32? col = null)
		{
			return sphere(new v4(rx, ry, rz, 0), pos, col);
		}
		public LdrSphere sphere(float radius, v4? pos = null, Colour32? col = null)
		{
			return sphere(radius, radius, radius, pos, col);
		}
		public LdrSphere facets(int divisions)
		{
			m_facets = new(divisions);
			return this;
		}

		// Create from bounding sphere
		public LdrSphere bsphere(BSphere bsphere)
		{
			if (bsphere == BSphere.Reset) return this;
			return sphere(bsphere.Radius).pos(bsphere.Centre);
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			var single = m_spheres.Count == 1 && !m_spheres[0].m_pos.HasValue && m_spheres[0].m_col == null;
			var per_item_colour = m_spheres.Any(x => x.m_col != null);

			res.Write(single ? EKeyword.Sphere : EKeyword.SphereList, m_name, m_colour, () =>
			{
				if (single)
				{
					res.Write(EKeyword.Data, m_spheres[0].m_radius.xyz);
				}
				else
				{
					if (per_item_colour)
						res.Write(EKeyword.PerItemColour);

					res.Write(EKeyword.Data, () =>
					{
						foreach (var s in m_spheres)
						{
							res.Append(s.m_radius.xyz, (s.m_pos ?? v4.Origin).xyz);
							if (per_item_colour)
								res.Append(s.m_col ?? Colour32.White);
						}
					});
				}
				res.Append(m_facets);
				base.WriteTo(res);
			});
		}
	}
	public class LdrText : LdrBase<LdrText>
	{
		private class Block
		{
			public readonly StringBuilder m_text = new();
			public LdrFont? m_font = null;
			public bool m_screen_space = false;
			public bool m_billboard = false;
			public bool m_billboard_3d = false;
			public Colour32? m_back_colour = null;
			public Serialiser.Anchor m_anchor = new();
			public Serialiser.Padding m_padding = new();
			public string? m_format = null;
			public static implicit operator bool(Block? b) => b != null && b.m_text.Length != 0;
		}
		private readonly List<Block> m_blocks = [];
		private Block m_current = new();

		/// <summary>Direct access to the string builder for the current block</summary>
		public new StringBuilder Text => m_current.m_text;

		/// <summary>Append text to the current block</summary>
		public LdrText text(string s)
		{
			m_current.m_text.Append(s);
			return this;
		}

		/// <summary>Screen space text</summary>
		public new LdrText screen_space(bool on = true)
		{
			m_current.m_screen_space = on;
			return this;
		}

		/// <summary>Billboard text</summary>
		public LdrText billboard(bool on = true)
		{
			m_current.m_billboard = on;
			return this;
		}

		/// <summary>3D Billboard text</summary>
		public LdrText billboard_3d(bool on = true)
		{
			m_current.m_billboard_3d = on;
			return this;
		}

		/// <summary>Background colour</summary>
		public LdrText back_colour(Colour32 col)
		{
			m_current.m_back_colour = col;
			return this;
		}

		/// <summary>The text font</summary>
		public new LdrFont font()
		{
			m_current.m_font ??= new();
			return m_current.m_font;
		}
		public new LdrText font(Action<LdrFont> a)
		{
			a(font());
			return this;
		}
		public LdrText font(string name, double? size = null, Colour32? colour = null)
		{
			font().name(name);
			if (size != null) font().size(size.Value);
			if (colour != null) font().colour(colour.Value);
			return this;
		}

		/// <summary>Anchor position</summary>
		public LdrText anchor(v2 anchor)
		{
			m_current.m_anchor = new(anchor);
			return this;
		}

		/// <summary>Padding</summary>
		public LdrText padding(float left, float top, float right, float bottom)
		{
			m_current.m_padding = new(left, top, right, bottom);
			return this;
		}
		public LdrText padding(float horizontal, float vertical)
		{
			return padding(horizontal, vertical, horizontal, vertical);
		}
		public LdrText padding(float p)
		{
			return padding(p, p, p, p);
		}

		/// <summary>Format string</summary>
		public LdrText format(string fmt)
		{
			m_current.m_format = fmt;
			return this;
		}

		/// <summary>CString text</summary>
		public LdrText cstring(string s)
		{
			m_current.m_text.Append(s);
			return this;
		}

		// 
		public LdrText new_block()
		{
			m_blocks.Add(m_current);
			m_current = new();
			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Text, m_name, m_colour, () =>
			{
				void WriteBlock(Block block)
				{
					if (block.m_font != null)
						block.m_font.WriteTo(res);
					if (block.m_screen_space)
						res.Write(EKeyword.ScreenSpace);
					if (block.m_billboard)
						res.Write(EKeyword.Billboard);
					if (block.m_billboard_3d)
						res.Write(EKeyword.Billboard3D);
					if (block.m_back_colour != null)
						res.Write(EKeyword.BackColour, block.m_back_colour.Value);
					res.Append(block.m_anchor);
					res.Append(block.m_padding);
					if (block.m_format != null)
						res.Write(EKeyword.Format, block.m_format);

					res.Write(EKeyword.Data, $"\"{block.m_text.ToString()}\"");
				}

				foreach (var block in m_blocks)
					WriteBlock(block);
				if (m_current)
					WriteBlock(m_current);

				base.WriteTo(res);
			});
		}

	}
	public class LdrTextStream : LdrBase<LdrTextStream>
	{
		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.TextStream);
		}
	}
	public class LdrTriangle : LdrBase<LdrTriangle>
	{
		private struct Tri { public v4 a, b, c; public Colour32 col; };
		private readonly List<Tri> m_tris = [];
		private Serialiser.PerItemColour m_per_item_colour = new();

		public LdrTriangle tri(v4 a, v4 b, v4 c, Colour32? colour = null)
		{
			m_tris.Add(new Tri{ a = a, b = b, c = c, col = colour ?? Colour32.White });
			if (colour != null) m_per_item_colour.m_per_item_colour = true;
			return this;
		}
		public LdrTriangle tris(Span<v4> verts, Span<int> faces)
		{
			Debug.Assert((faces.Length % 3) == 0);
			for (var i = 0; i < faces.Length; i += 3)
				tri(verts[faces[i+0]], verts[faces[i+1]], verts[faces[i+2]]);

			return this;
		}

		/// <inheritdoc/>
		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Triangle, m_name, m_colour, () =>
			{
				res.Write(EKeyword.Data, () =>
				{
					foreach (var tri in m_tris)
					{
						res.Append(tri.a.xyz, tri.b.xyz, tri.c.xyz);
						if (m_per_item_colour.m_per_item_colour)
							res.Append(tri.col);
					}
				});
				base.WriteTo(res);
			});
		}
	}
	public class LdrTube : LdrBase<LdrTube>
	{
		// Cross section types
		public enum ECrossSection { Round, Square, Polygon }

		private class Pt { public v4 pt; public Colour32 col; }
		private readonly List<Pt> m_points = [];
		private ECrossSection m_cs_type = ECrossSection.Round;
		private v2 m_cs_radius = new(0.2f, 0.2f);
		private readonly List<v2> m_cs_polygon = [];
		private Serialiser.Facets m_cs_facets = new();
		private Serialiser.Smooth m_cs_smooth = new();
		private Serialiser.PerItemColour m_per_item_colour = new();
		private Serialiser.Smooth m_smooth = new();
		private Serialiser.Closed m_closed = new();

		// Cross section configuration
		public LdrTube cross_section_round(float rx, float ry = 0)
		{
			m_cs_type = ECrossSection.Round;
			m_cs_radius = new v2(rx, ry != 0 ? ry : rx);
			return this;
		}
		public LdrTube cross_section_square(float rx, float ry = 0)
		{
			m_cs_type = ECrossSection.Square;
			m_cs_radius = new v2(rx, ry != 0 ? ry : rx);
			return this;
		}
		public LdrTube cross_section_polygon(IEnumerable<v2> pts)
		{
			m_cs_type = ECrossSection.Polygon;
			m_cs_polygon.AddRange(pts);
			return this;
		}
		public LdrTube cross_section_facets(int facets)
		{
			m_cs_facets = new(facets);
			return this;
		}
		public LdrTube cross_section_smooth(bool on = true)
		{
			m_cs_smooth = new(on);
			return this;
		}

		// Path points
		public LdrTube pt(v4 point, Colour32? colour = null)
		{
			m_points.Add(new Pt { pt = point, col = colour ?? Colour32.White });
			if (colour != null) m_per_item_colour.m_per_item_colour = true;
			return this;
		}
		public LdrTube pt(v3 point, Colour32? colour = null)
		{
			return pt(point.w1, colour);
		}
		public LdrTube smooth(bool on = true)
		{
			m_smooth = new(on);
			return this;
		}
		public LdrTube closed(bool on = true)
		{
			m_closed = new(on);
			return this;
		}

		public override void WriteTo(IWriter res)
		{
			res.Write(EKeyword.Tube, m_name, m_colour, () =>
			{
				res.Write(EKeyword.CrossSection, () =>
				{
					switch (m_cs_type)
					{
						case ECrossSection.Round:
							res.Write(EKeyword.Round, m_cs_radius);
							break;
						case ECrossSection.Square:
							res.Write(EKeyword.Square, m_cs_radius);
							break;
						case ECrossSection.Polygon:
							res.Write(EKeyword.Polygon, () =>
							{
								foreach (var p in m_cs_polygon)
									res.Append(p);
							});
							break;
					}
					res.Append(m_cs_facets, m_cs_smooth);
				});
				res.Append(m_per_item_colour);
				res.Write(EKeyword.Data, () =>
				{
					foreach (var p in m_points)
					{
						res.Append(p.pt.xyz);
						if (m_per_item_colour.m_per_item_colour)
							res.Append(p.col);
					}
				});
				res.Append(m_smooth, m_closed);
				base.WriteTo(res);
			});
		}
	}
}

#if PR_UNITTESTS
namespace Rylogic.UnitTests
{
	/// <summary>Helper for validating LDraw output using the native View3d parser</summary>
	static class View3dValidator
	{
		private static bool s_attempted;
		private static bool s_available;
		private static View3d? s_view3d;

		/// <summary>The shared View3d instance, or null when the native DLL is unavailable.</summary>
		public static View3d? Instance
		{
			get
			{
				return Init() ? s_view3d : null;
			}
		}

		/// <summary>Try to initialise View3d for validation. Returns true if available.</summary>
		private static bool Init()
		{
			if (s_attempted) return s_available;
			s_attempted = true;

			try
			{
				// Find the repo root by walking up from the assembly location
				var dir = Path.GetDirectoryName(typeof(View3dValidator).Assembly.Location);
				for (; dir != null; dir = Path.GetDirectoryName(dir))
				{
					if (File.Exists(Path.Combine(dir, "Directory.Build.props")))
						break;
				}
				if (dir == null) return false;

				// view3d-12.dll depends on dxcompiler.dll which lives in the obj build output.
				// Add it to the DLL search path so that LoadLibraryEx can find it.
				var platform = Environment.Is64BitProcess ? "x64" : "x86";
				var config = Utility.Util.IsDebug ? "Debug" : "Release";
				var dxc_dir = Path.Combine(dir, "obj", "view3d-12", platform, config, "lib", platform);
				if (Directory.Exists(dxc_dir))
					Interop.Win32.Kernel32.AddDllDirectory(dxc_dir);

				// Load the View3d DLL from the repo's lib directory
				if (!View3d.LoadDll(dir + @"\lib\$(platform)\$(config)", throw_if_missing: false))
					return false;

				s_view3d = View3d.Create();
				s_available = true;
				return true;
			}
			catch
			{
				return false;
			}
		}

		/// <summary>
		/// Validate text output by parsing with View3d.
		/// Silently skips if View3d is not available.
		/// </summary>
		public static void ValidateText(LDraw.Builder builder)
		{
			if (!Init()) return;

			var text = builder.ToString();
			using var obj = new View3d.Object(text, false, null);
			Assert.True(obj.Handle != IntPtr.Zero);
		}

		/// <summary>
		/// Validate binary output by saving to a temp .bdr file and loading with View3d.
		/// Silently skips if View3d is not available.
		/// </summary>
		public static void ValidateBinary(LDraw.Builder builder)
		{
			if (!Init()) return;

			var temp_dir = Path.Combine(Path.GetTempPath(), "LDrawTests");
			Directory.CreateDirectory(temp_dir);
			var bdr_path = Path.Combine(temp_dir, $"test_{Guid.NewGuid():N}.bdr");
			try
			{
				builder.Save(bdr_path, LDraw.ESaveFlags.Binary);
				using var obj = new View3d.Object(bdr_path, true, null);
				Assert.True(obj.Handle != IntPtr.Zero);
			}
			finally
			{
				if (File.Exists(bdr_path)) File.Delete(bdr_path);
			}
		}
	}

	[TestFixture]
	public class TestLdrawBuilderText
	{
		[Test]
		public void TestTextBox()
		{
			var builder = new LDraw.Builder();
			builder.Box("b", new Colour32(0xFF00FF00)).box(1).o2w(m4x4.Identity);
			var str = builder.ToString();
			Assert.Equal("*Box b FF00FF00 {*Data {1 1 1}}", str);
		}

		[Test]
		public void TestLine()
		{
			var builder = new LDraw.Builder();
			builder.Line("a", 0xFF00FF00).style(LDraw.ELineStyle.LineStrip).line_to(v4.ZAxis.w1);
			var str = builder.ToString();
			Assert.Equal("*Line a FF00FF00 {*Style {LineStrip} *Data {0 0 1 0 0 1}}", str);
		}

		[Test]
		public void TestGroup()
		{
			var builder = new LDraw.Builder();
			builder.Group("g", 0xFF00FF00u);
			var str = builder.ToString();
			Assert.Equal("*Group g FF00FF00 {}", str);
		}

		[Test]
		public void TestFlipbook()
		{
			var builder = new LDraw.Builder();
			var grp = builder.Group("fb").flipbook(x => x.style("PingPong").frame_rate(4));
			grp.Box("f0").box(1);
			grp.Box("f1").box(2);
			var str = builder.ToString();
			Assert.Equal("*Group fb FFFFFFFF {*Flipbook {*Style {PingPong} *FrameRate {4}} *Box f0 FFFFFFFF {*Data {1 1 1}} *Box f1 FFFFFFFF {*Data {2 2 2}}}", str);
		}

		[Test]
		public void TestInstance()
		{
			var builder = new LDraw.Builder();
			builder.Instance("i", 0xFFFF0000u).inst("model_ref");
			var str = builder.ToString();
			Assert.Equal("*Instance i FFFF0000 {*Data {model_ref}}", str);
		}

		[Test]
		public void TestTextObj()
		{
			var builder = new LDraw.Builder();
			builder.Text("t", 0xFF00FF00u).text("hello");
			var str = builder.ToString();
			Assert.Equal("*Text t FF00FF00 {*Data {\"hello\"}}", str);
		}

		[Test]
		public void TestLightSource()
		{
			var builder = new LDraw.Builder();
			builder.LightSource("light", 0xFF00FF00u).style("Spot").diffuse(new Colour32(0xFF0000FF));
			var str = builder.ToString();
			Assert.Equal("*LightSource light FF00FF00 {*Style {Spot} *Diffuse {FF0000FF}}", str);
		}

		[Test]
		public void TestPoint()
		{
			var builder = new LDraw.Builder();
			builder.Point("p", 0xFF00FF00u).style(LDraw.EPointStyle.Circle).pt(new v4(1, 2, 3, 1));
			var str = builder.ToString();
			Assert.Equal("*Point p FF00FF00 {*Style {Circle} *Data {1 2 3}}", str);
		}

		[Test]
		public void TestLineBox()
		{
			var builder = new LDraw.Builder();
			builder.LineBox("lb", 0xFF00FF00u).dim(2, 3, 4);
			var str = builder.ToString();
			Assert.Equal("*LineBox lb FF00FF00 {*Data {2 3 4}}", str);
		}

		[Test]
		public void TestGrid()
		{
			var builder = new LDraw.Builder();
			builder.Grid("grid", 0xFF00FF00u).wh(10, 10).divisions(5, 5);
			var str = builder.ToString();
			Assert.Equal("*Grid grid FF00FF00 {*Data {10 10 5 5}}", str);
		}

		[Test]
		public void TestCoordFrame()
		{
			var builder = new LDraw.Builder();
			builder.CoordFrame("cf", 0xFF00FF00u).scale(2);
			var str = builder.ToString();
			Assert.Equal("*CoordFrame cf FF00FF00 {*Scale {2}}", str);
		}

		[Test]
		public void TestCircle()
		{
			var builder = new LDraw.Builder();
			builder.Circle("c", 0xFF00FF00u).circle(5).solid(true);
			var str = builder.ToString();
			Assert.Equal("*Circle c FF00FF00 {*Data {5} *Solid {true}}", str);
		}

		[Test]
		public void TestPie()
		{
			var builder = new LDraw.Builder();
			builder.Pie("pie", 0xFF00FF00u).pie(0, 90, 0.5f, 1.5f);
			var str = builder.ToString();
			Assert.Equal("*Pie pie FF00FF00 {*Data {0 90 0.5 1.5}}", str);
		}

		[Test]
		public void TestPieMultiWedge()
		{
			var builder = new LDraw.Builder();
			builder.Pie("pie", 0xFF00FF00u).wedge(0, 90, 0.5f, 1.5f).wedge(100, 180, 1, 2);
			var str = builder.ToString();
			Assert.Equal("*Pie pie FF00FF00 {*Data {0 90 0.5 1.5} *Data {100 180 1 2}}", str);
		}

		[Test]
		public void TestPieMultiWedgeCentre()
		{
			var builder = new LDraw.Builder();
			builder.Pie("pie", 0xFF00FF00u).wedge(0, 90, 0.5f, 1.5f).wedge(100, 180, 1, 2, 3, 3);
			var str = builder.ToString();
			Assert.Equal("*Pie pie FF00FF00 {*Data {0 90 0.5 1.5} *Data {100 180 1 2 3 3}}", str);
		}

		[Test]
		public void TestRect()
		{
			var builder = new LDraw.Builder();
			builder.Rect("r", 0xFF00FF00u).rect(3, 2);
			var str = builder.ToString();
			Assert.Equal("*Rect r FF00FF00 {*Data {3 2}}", str);
		}

		[Test]
		public void TestPolygon()
		{
			var builder = new LDraw.Builder();
			builder.Polygon("pg", 0xFF00FF00u).pt(0, 0).pt(1, 0).pt(0.5f, 1);
			var str = builder.ToString();
			Assert.Equal("*Polygon pg FF00FF00 {*Data {0 0 1 0 0.5 1}}", str);
		}

		[Test]
		public void TestPolygonMulti()
		{
			var builder = new LDraw.Builder();
			builder.Polygon("pg", 0xFF00FF00u)
				.pt(0, 0).pt(1, 0).pt(0.5f, 1)
				.poly().pt(2, 0).pt(3, 0).pt(3, 1).pt(2, 1);
			var str = builder.ToString();
			Assert.Equal("*Polygon pg FF00FF00 {*Data {0 0 1 0 0.5 1} *Data {2 0 3 0 3 1 2 1}}", str);
		}

		[Test]
		public void TestTriangle()
		{
			var builder = new LDraw.Builder();
			builder.Triangle("tri", 0xFF00FF00u).tri(v4.Origin, new v4(1, 0, 0, 1), new v4(0, 1, 0, 1));
			var str = builder.ToString();
			Assert.Equal("*Triangle tri FF00FF00 {*Data {0 0 0 1 0 0 0 1 0}}", str);
		}

		[Test]
		public void TestQuad()
		{
			var builder = new LDraw.Builder();
			builder.Quad("q", 0xFF00FF00u).quad(new v4(0, 0, 0, 1), new v4(1, 0, 0, 1), new v4(1, 1, 0, 1), new v4(0, 1, 0, 1));
			var str = builder.ToString();
			Assert.Equal("*Quad q FF00FF00 {*Data {0 0 0 1 0 0 1 1 0 0 1 0}}", str);
		}

		[Test]
		public void TestPlane()
		{
			var builder = new LDraw.Builder();
			builder.Plane("pl", 0xFF00FF00u).wh(5, 5);
			var str = builder.ToString();
			Assert.Equal("*Plane pl FF00FF00 {*Data {5 5}}", str);
		}

		[Test]
		public void TestRibbon()
		{
			var builder = new LDraw.Builder();
			builder.Ribbon("rib", 0xFF00FF00u).pt(new v4(0, 0, 0, 1)).pt(new v4(1, 0, 0, 1)).pt(new v4(2, 0, 0, 1)).width(0.5f);
			var str = builder.ToString();
			Assert.Equal("*Ribbon rib FF00FF00 {*Data {0 0 0 1 0 0 2 0 0} *Width {0.5}}", str);
		}

		[Test]
		public void TestBoxList()
		{
			var builder = new LDraw.Builder();
			builder.Box("bl", 0xFF00FF00u).box(1, 1, 1).box(2, 2, 2, new v4(3, 0, 0, 1));
			var str = builder.ToString();
			Assert.Equal("*BoxList bl FF00FF00 {*Data {1 1 1 0 0 0 2 2 2 3 0 0}}", str);
		}

		[Test]
		public void TestFrustum()
		{
			var builder = new LDraw.Builder();
			builder.Frustum("fr", 0xFF00FF00u).wh(4, 3).nf(1, 100);
			var str = builder.ToString();
			Assert.Equal("*FrustumWH fr FF00FF00 {*Data {4 3 1 100}}", str);
		}

		[Test]
		public void TestSphere()
		{
			var builder = new LDraw.Builder();
			builder.Sphere("s", 0xFF00FF00u).sphere(3);
			var str = builder.ToString();
			Assert.Equal("*Sphere s FF00FF00 {*Data {3 3 3}}", str);
		}

		[Test]
		public void TestSphereList()
		{
			var builder = new LDraw.Builder();
			builder.Sphere("s", 0xFF00FF00u).sphere(3, new v4(1,1,1,1)).sphere(1, 2, 3, new v4(2,2,2,1));
			var str = builder.ToString();
			Assert.Equal("*SphereList s FF00FF00 {*Data {3 3 3 1 1 1 1 2 3 2 2 2}}", str);
		}

		[Test]
		public void TestCylinder()
		{
			var builder = new LDraw.Builder();
			builder.Cylinder("cyl", 0xFF00FF00u).cylinder(3, 1);
			var str = builder.ToString();
			Assert.Equal("*Cylinder cyl FF00FF00 {*Data {3 1 1}}", str);
		}

		[Test]
		public void TestCylinderEndCaps()
		{
			// Default layer count
			{
				var builder = new LDraw.Builder();
				builder.Cylinder("cyl", 0xFF00FF00u).cylinder(3, 1).end_caps();
				var str = builder.ToString();
				Assert.Equal("*Cylinder cyl FF00FF00 {*Data {3 1 1} *EndCaps {}}", str);
			}
			// Explicit layer count
			{
				var builder = new LDraw.Builder();
				builder.Cylinder("cyl", 0xFF00FF00u).cylinder(3, 1).end_caps(6);
				var str = builder.ToString();
				Assert.Equal("*Cylinder cyl FF00FF00 {*Data {3 1 1} *EndCaps {6}}", str);
			}
		}

		[Test]
		public void TestCone()
		{
			var builder = new LDraw.Builder();
			builder.Cone("cone", 0xFF00FF00u).angle(30).height(5);
			var str = builder.ToString();
			Assert.Equal("*Cone cone FF00FF00 {*Data {30 0 5}}", str);
		}

		[Test]
		public void TestTube()
		{
			var builder = new LDraw.Builder();
			builder.Tube("tube", 0xFF00FF00u).cross_section_round(0.5f).pt(new v4(0, 0, 0, 1)).pt(new v4(1, 0, 0, 1)).pt(new v4(2, 0, 0, 1));
			var str = builder.ToString();
			Assert.Equal("*Tube tube FF00FF00 {*CrossSection {*Round {0.5 0.5}} *Data {0 0 0 1 0 0 2 0 0}}", str);
		}

		[Test]
		public void TestMesh()
		{
			var builder = new LDraw.Builder();
			builder.Mesh("m", 0xFF00FF00u).vert(0, 0, 0).vert(1, 0, 0).vert(0, 1, 0).face(0, 1, 2);
			var str = builder.ToString();
			Assert.Equal("*Mesh m FF00FF00 {*Verts {0 0 0 1 0 0 0 1 0} *Faces {0 1 2}}", str);
		}

		[Test]
		public void TestConvexHull()
		{
			var builder = new LDraw.Builder();
			builder.ConvexHull("ch", 0xFF00FF00u).vert(0, 0, 0).vert(1, 0, 0).vert(0, 1, 0).vert(0, 0, 1);
			var str = builder.ToString();
			Assert.Equal("*ConvexHull ch FF00FF00 {*Data {0 0 0 1 0 0 0 1 0 0 0 1}}", str);
		}

		[Test]
		public void TestChart()
		{
			var builder = new LDraw.Builder();
			var chart = builder.Chart("chart", 0xFF00FF00u).dim(2).data(0, 1, 1, 2, 2, 3);
			chart.Series("plot", 0xFF0000FFu).xaxis("C0").yaxis("C1");
			var str = builder.ToString();
			Assert.Equal("*Chart chart FF00FF00 {*Dim {2} *Data {0 1 1 2 2 3} *Series plot FF0000FF {*XAxis {\"C0\"} *YAxis {\"C1\"}}}", str);
		}

		[Test]
		public void TestEquation()
		{
			var builder = new LDraw.Builder();
			builder.Equation("eq", 0xFF00FF00u).equation("sin(x)").resolution(100);
			var str = builder.ToString();
			Assert.Equal("*Equation eq FF00FF00 {*Data {\"sin(x)\"} *Resolution {100}}", str);
		}
	}

	// Serial because View3d is a single-threaded process singleton, shared with other fixtures that use it.
	[TestFixture]
	[TestFlags(EUnitTestFlags.Serial)]
	public class TestLdrawBulderBinary
	{
		[Test]
		public void TestTextBox()
		{
			var builder = new LDraw.Builder();
			builder.Box("b", 0xFF00FF00).box(1).o2w(m4x4.Identity);
			var mem = builder.ToBinary().ToArray();
			Assert.Equal(mem.Length, 49);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestLine()
		{
			var builder = new LDraw.Builder();
			builder.Line("a", 0xFF00FF00).style(LDraw.ELineStyle.LineStrip).line_to(v4.ZAxis.w1);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestArrow()
		{
			var builder = new LDraw.Builder();
			builder.Line("a", 0xFF00FF00).arrow(LDraw.EArrowType.Fwd).strip(v4.Origin).line_to(v4.ZAxis.w1);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestCommands()
		{
			// Commands are control data, not geometry — skip View3d validation
			var builder = new LDraw.Builder();
			builder.Box("b", 0xFF00FF00).box(1);
			builder.Commands()
				.object_transform("b", m4x4.Transform(v4.ZAxis, 0.3f, v4.Origin));
			var mem = builder.ToBinary();
			Assert.True(mem.Length > 0);
		}

		[Test]
		public void TestBinaryGroup()
		{
			var builder = new LDraw.Builder();
			builder.Group("g", 0xFF00FF00u);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryFlipbook()
		{
			var builder = new LDraw.Builder();
			var grp = builder.Group("fb").flipbook(x => x.style("Repeat").frame_rate(2));
			grp.Box("f0").box(1);
			grp.Box("f1").box(2);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryInstance()
		{
			// Instance references a model that doesn't exist — skip View3d validation
			var builder = new LDraw.Builder();
			builder.Instance("i", 0xFFFF0000u).inst("model_ref");
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
		}

		[Test]
		public void TestBinaryText()
		{
			var builder = new LDraw.Builder();
			builder.Text("t", 0xFF00FF00u).text("hello");
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryLightSource()
		{
			var builder = new LDraw.Builder();
			builder.LightSource("light", 0xFF00FF00u).style("Spot");
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryPoint()
		{
			var builder = new LDraw.Builder();
			builder.Point("p", 0xFF00FF00u).pt(new v4(1, 2, 3, 1));
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryLineBox()
		{
			var builder = new LDraw.Builder();
			builder.LineBox("lb", 0xFF00FF00u).dim(2, 3, 4);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryGrid()
		{
			var builder = new LDraw.Builder();
			builder.Grid("grid", 0xFF00FF00u).wh(10, 10).divisions(5, 5);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryCoordFrame()
		{
			var builder = new LDraw.Builder();
			builder.CoordFrame("cf", 0xFF00FF00u).scale(2);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryCircle()
		{
			var builder = new LDraw.Builder();
			builder.Circle("c", 0xFF00FF00u).circle(5);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryPie()
		{
			var builder = new LDraw.Builder();
			builder.Pie("pie", 0xFF00FF00u).pie(0, 90, 0.5f, 1.5f);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryPieMultiWedge()
		{
			var builder = new LDraw.Builder();
			builder.Pie("pie", 0xFF00FF00u).wedge(0, 90, 0.5f, 1.5f).wedge(100, 180, 1, 2).wedge(200, 260, 0.5f, 2.5f);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryRect()
		{
			var builder = new LDraw.Builder();
			builder.Rect("r", 0xFF00FF00u).rect(3, 2);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryPolygon()
		{
			var builder = new LDraw.Builder();
			builder.Polygon("pg", 0xFF00FF00u).pt(0, 0).pt(1, 0).pt(0.5f, 1);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryPolygonMulti()
		{
			var builder = new LDraw.Builder();
			builder.Polygon("pg", 0xFF00FF00u)
				.pt(0, 0).pt(1, 0).pt(0.5f, 1)
				.poly().pt(2, 0).pt(3, 0).pt(3, 1).pt(2, 1)
				.solid(true);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryTriangle()
		{
			var builder = new LDraw.Builder();
			builder.Triangle("tri", 0xFF00FF00u).tri(v4.Origin, new v4(1, 0, 0, 1), new v4(0, 1, 0, 1));
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryQuad()
		{
			var builder = new LDraw.Builder();
			builder.Quad("q", 0xFF00FF00u).quad(new v4(0, 0, 0, 1), new v4(1, 0, 0, 1), new v4(1, 1, 0, 1), new v4(0, 1, 0, 1));
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryPlane()
		{
			var builder = new LDraw.Builder();
			builder.Plane("pl", 0xFF00FF00u).wh(5, 5);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryRibbon()
		{
			var builder = new LDraw.Builder();
			builder.Ribbon("rib", 0xFF00FF00u).pt(new v4(0, 0, 0, 1)).pt(new v4(1, 0, 0, 1)).pt(new v4(2, 0, 0, 1)).width(0.5f);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryBox()
		{
			var builder = new LDraw.Builder();
			builder.Box("b", 0xFF00FF00u).box(2, 3, 4);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryBoxList()
		{
			var builder = new LDraw.Builder();
			builder.Box("bl", 0xFF00FF00u).box(1, 1, 1).box(2, 2, 2, new v4(3, 0, 0, 1));
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryFrustum()
		{
			var builder = new LDraw.Builder();
			builder.Frustum("fr", 0xFF00FF00u).wh(4, 3).nf(1, 100);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinarySphere()
		{
			var builder = new LDraw.Builder();
			builder.Sphere("s", 0xFF00FF00u).sphere(3);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryCylinder()
		{
			var builder = new LDraw.Builder();
			builder.Cylinder("cyl", 0xFF00FF00u).cylinder(3, 1);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryCone()
		{
			var builder = new LDraw.Builder();
			builder.Cone("cone", 0xFF00FF00u).angle(30).height(5);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryTube()
		{
			var builder = new LDraw.Builder();
			builder.Tube("tube", 0xFF00FF00u).cross_section_round(0.5f).pt(new v4(0, 0, 0, 1)).pt(new v4(1, 0, 0, 1));
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryMesh()
		{
			var builder = new LDraw.Builder();
			builder.Mesh("m", 0xFF00FF00u).vert(0, 0, 0).vert(1, 0, 0).vert(0, 1, 0).face(0, 1, 2);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryConvexHull()
		{
			var builder = new LDraw.Builder();
			builder.ConvexHull("ch", 0xFF00FF00u).vert(0, 0, 0).vert(1, 0, 0).vert(0, 1, 0).vert(0, 0, 1);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryChart()
		{
			var builder = new LDraw.Builder();
			var chart = builder.Chart("chart", 0xFF00FF00u).dim(2).data(0, 1, 1, 2, 2, 3);
			chart.Series("plot", 0xFF0000FFu).xaxis("C0").yaxis("C1");
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}

		[Test]
		public void TestBinaryEquation()
		{
			var builder = new LDraw.Builder();
			builder.Equation("eq", 0xFF00FF00u).equation("sin(x)").resolution(100);
			var mem = builder.ToBinary().ToArray();
			Assert.True(mem.Length > 0);
			View3dValidator.ValidateBinary(builder);
		}
	}
}
#endif
