#if PR_UNITTESTS
using System;
using System.IO;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using Rylogic.D3D12;
using Rylogic.Gfx;
using Rylogic.Gfx.UI.Json;
using Rylogic.Interop.Win32;
using Rylogic.UnitTests;
using Rylogic.Utility;

namespace Rylogic.Gfx.UI;

/// <summary>Progress descriptors, wire packing, style equality, and declarative round trips.</summary>
[TestFixture]
public sealed class TestUiProgressBar
{
	/// <summary>Queued descriptors and visuals retain the exact value supplied at Upsert time.</summary>
	[Test]
	public void DescriptorAndStyleSnapshots()
	{
		var progress = new UiControlDesc { Id = new ControlId(2), ParentId = new ControlId(1), Type = EControlType.ProgressBar, Value = 0.25f, IsIndeterminate = true };
		var clone = progress.DeepClone();
		var builder = new UiTransactionBuilder().Upsert(progress);
		progress.Value = 0.75f;
		progress.IsIndeterminate = false;
		Assert.Equal(0.25f, clone.Value);
		Assert.Equal(true, clone.IsIndeterminate);
		Assert.Equal(0.25f, builder.DebugControls[0].m_value);
		Assert.Equal(1, builder.DebugControls[0].m_is_indeterminate);
		Assert.Equal(Native.StructVersion, builder.DebugControls[0].m_header.m_version);
		var visual = new StyleVisual(Colour.TransparentBlack, foreground: new Colour(0, 1, 0, 1));
		var different = new StyleVisual(Colour.TransparentBlack, foreground: new Colour(1, 0, 0, 1));
		Assert.Equal(false, visual == different);
		var style = new UiStyleDesc { Id = new StyleId(1) };
		style.SetVisual(EStateChannel.Normal, visual);
		builder.AddStyle(style);
		style.SetVisual(EStateChannel.Normal, different);
		Assert.Equal(visual, builder.DebugStyles[0].GetVisual(0));
	}

	/// <summary>Schema 2's optional progress properties serialize canonically and reject invalid completion.</summary>
	[Test]
	public void JsonRoundTripAndValidation()
	{
		const string json = """
			{
			  "schema_version": 3,
			  "styles": [{"id": 10, "states": {"Normal": {"visual": {"fill": "#202020FF", "foreground": "#00FF00FF", "thumb": "#0000FFFF"}}}}],
			  "tree": [{"id": 1, "type": "Root", "children": [
			    {"id": 2, "type": "ProgressBar", "style_id": 10, "value": 0.25, "is_indeterminate": true, "layout": {"width": 100, "height": 20}}
			  ]}]
			}
			""";
		var document = UiDocument.Parse(json);
		var canonical = document.Serialize();
		var parsed = UiDocument.Parse(canonical);
		Assert.Equal(canonical, parsed.Serialize());
		Assert.Equal(document.Controls[1], parsed.Controls[1]);
		Assert.Equal(document.Styles[0], parsed.Styles[0]);
		Assert.Equal(0.25f, parsed.ToTransactionBuilder().DebugControls[1].m_value);
		Assert.Equal(1, parsed.ToTransactionBuilder().DebugControls[1].m_is_indeterminate);
		Assert.Equal(new Colour(0, 1, 0, 1), parsed.Styles[0].GetVisual(EStateChannel.Normal).m_foreground);
				Assert.Equal(new Colour(0, 0, 1, 1), parsed.Styles[0].GetVisual(EStateChannel.Normal).m_thumb);
				foreach (var value in new[] { "-0.01", "1.01", "1e100" })
		{
			Assert.Throws<UiJsonException>(() => UiDocument.Parse(json.Replace("\"value\": 0.25", "\"value\": " + value)));
		}
		var defaults = UiDocument.Parse("""{"schema_version":3,"tree":[{"id":1,"type":"Root","children":[{"id":2,"type":"ProgressBar"}]}]}""");
		Assert.Equal(0f, defaults.Controls[1].Value);
		Assert.Equal(false, defaults.Controls[1].IsIndeterminate);
	}

	/// <summary>The changed ABI records match their native layouts and expose decoded numeric semantics.</summary>
	[Test]
	public void AbiAndSemantics()
	{
		Native.EnsureLoaded();
		Assert.Equal(0x000C0000U, Native.View3DUI_ApiVersion());
		Native.Check(Native.View3DUI_StructSize(EStructId.Control, out var control_size));
		Native.Check(Native.View3DUI_StructSize(EStructId.Style, out var style_size));
		Native.Check(Native.View3DUI_StructSize(EStructId.SemanticNode, out var semantic_size));
		Assert.Equal((uint)Marshal.SizeOf<Native.ControlDesc>(), control_size);
		Assert.Equal((uint)Marshal.SizeOf<Native.StyleDesc>(), style_size);
		Assert.Equal((uint)Marshal.SizeOf<Native.SemanticNode>(), semantic_size);
		var node = new UiSemanticNode(new ControlId(2), new ControlId(1), EControlType.ProgressBar, "Work", "", "", ESemanticState.Visible,
			ESemanticAction.None, ESemanticTextFlag.None, 0, 0, 0, 0, 0, 0, new Rect(0, 0, 100, 20), 1, 1, 0.25f, true);
		Assert.Equal(0.25f, node.ProgressValue);
		Assert.Equal(true, node.IsIndeterminate);
	}

	/// <summary>Managed masked TextBox descriptors snapshot, pack, and round-trip through JSON.</summary>
	[Test]
	public void MaskedTextBoxDescriptorAndJson()
	{
		var control = new UiControlDesc { Id = new ControlId(2), ParentId = new ControlId(1), Type = EControlType.TextBox, Masked = true };
		var builder = new UiTransactionBuilder().Upsert(control);
		control.Masked = false;
		Assert.Equal(1, builder.DebugControls[0].m_masked);
		Assert.Equal(true, builder.DebugDecodeBlobText(builder.DebugControls[0].m_text_offset, builder.DebugControls[0].m_text_length).Length == 0);

		var document = UiDocument.Parse("""{"schema_version":3,"tree":[{"id":1,"type":"Root","children":[{"id":2,"type":"TextBox","masked":true}]}]}""");
		var canonical = document.Serialize();
		Assert.True(canonical.Contains("\"masked\": true"));
		var parsed = UiDocument.Parse(canonical);
		Assert.Equal(true, parsed.Controls[1].Masked);
		Assert.Equal(1, parsed.ToTransactionBuilder().DebugControls[1].m_masked);
	}
}

/// <summary>Slider managed descriptors, typed events, JSON authoring, semantics, and native interaction.</summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // Uses the single-threaded View3d singleton via UiTestDevice
public sealed class TestUiSlider
{
	/// <summary>Managed descriptors snapshot all range fields and expose a typed numeric proposal accessor.</summary>
	[Test]
	public void DescriptorAndEventShape()
	{
		// Snapshot the descriptor, then verify the public typed proposal contract.
		var slider = new UiControlDesc { Id = new ControlId(2), ParentId = new ControlId(1), Type = EControlType.Slider, Value = 2, Minimum = -2, Maximum = 6, Step = 0.5f };
		var builder = new UiTransactionBuilder().Upsert(slider);
		slider.Value = 4;
		Assert.Equal(2f, builder.DebugControls[0].m_value);
		Assert.Equal(-2f, builder.DebugControls[0].m_minimum);
		Assert.Equal(6f, builder.DebugControls[0].m_maximum);
		Assert.Equal(0.5f, builder.DebugControls[0].m_step);

		var proposal = new UiEvent(new ControlId(2), EEventKind.ValueChangeProposed, 3, 9, 0, string.Empty, true, 2.5);
		Assert.True(proposal.HasNumericValue);
		Assert.Equal(2.5, proposal.NumericValue);
		Assert.Equal(2.5, proposal.ProposedValue);
		Assert.Throws<InvalidOperationException>(() => new UiEvent(new ControlId(2), EEventKind.CommandInvoked, 3, 10, 0, string.Empty).ProposedValue.ToString());
	}

	/// <summary>Slider JSON round-trips canonically and rejects every invalid scalar relationship at the authoring boundary.</summary>
	[Test]
	public void JsonRoundTripAndValidation()
	{
		// Round-trip one valid non-normalized range before exercising invalid relationships.
		const string json = """
			{"schema_version":3,"tree":[{"id":1,"type":"Root","children":[
			  {"id":2,"type":"Slider","value":2,"minimum":-2,"maximum":6,"step":0.5,"focusable":true,"layout":{"width":100,"height":20}}
			]}]}
			""";
		var document = UiDocument.Parse(json);
		var canonical = document.Serialize();
		var slider = UiDocument.Parse(canonical).Controls[1];
		Assert.Equal(EControlType.Slider, slider.Type);
		Assert.Equal(2f, slider.Value);
		Assert.Equal(-2f, slider.Minimum);
		Assert.Equal(6f, slider.Maximum);
		Assert.Equal(0.5f, slider.Step);
		foreach (var replacement in new[]
		{
			"\"value\":7,\"minimum\":-2,\"maximum\":6,\"step\":0.5",
			"\"value\":2,\"minimum\":6,\"maximum\":6,\"step\":0.5",
			"\"value\":2,\"minimum\":-2,\"maximum\":6,\"step\":0",
			"\"value\":2,\"minimum\":-2,\"maximum\":6,\"step\":9",
		})
		{
			Assert.Throws<UiJsonException>(() => UiDocument.Parse(json.Replace("\"value\":2,\"minimum\":-2,\"maximum\":6,\"step\":0.5", replacement)));
		}
	}

	/// <summary>A live managed context receives a culture-independent numeric proposal and keeps accepted semantics authoritative until reconciliation.</summary>
	[Test]
	public void NativeProposalAndReconciliation()
	{
		// Skip only when the environment cannot create the native D3D12-backed context.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root };
		var slider = new UiControlDesc
		{
			Id = new ControlId(2),
			ParentId = root.Id,
			Type = EControlType.Slider,
			Focusable = true,
			Value = 2,
			Minimum = -2,
			Maximum = 6,
			Step = 0.5f,
			Layout = new UiLayoutParams { Width = 100, Height = 20, HAlign = EHAlign.Left, VAlign = EVAlign.Top },
		};
		new UiTransactionBuilder().Upsert(root).Upsert(slider).Apply(context, 0, 1);
		context.Update(new ViewportState(200, 80, 200, 80, 0, 0, 200, 80, 96, 0));
		context.InjectInput(new NormalizedInput(EInputKind.PointerButtonDown, pointer_x: 75, pointer_y: 10, button: EPointerButton.Left));
		context.InjectInput(new NormalizedInput(EInputKind.PointerButtonUp, pointer_x: 75, pointer_y: 10, button: EPointerButton.Left));
		var proposal = Array.Find(context.DrainEvents(), x => x.Kind == EEventKind.ValueChangeProposed);
		Assert.True(proposal != null);
		Assert.Equal(4.0, proposal!.ProposedValue);
		Assert.Equal(2f, Array.Find(context.CaptureSemantics(), x => x.Id == slider.Id)!.RangeValue);

		slider.Value = (float)proposal.ProposedValue;
		new UiTransactionBuilder().Upsert(slider).Apply(context, 1, 2);
		context.Update(new ViewportState(200, 80, 200, 80, 0, 0, 200, 80, 96, 1));
		var semantic = Array.Find(context.CaptureSemantics(), x => x.Id == slider.Id)!;
		Assert.Equal(4f, semantic.RangeValue);
		Assert.Equal(-2f, semantic.RangeMinimum);
		Assert.Equal(6f, semantic.RangeMaximum);
		Assert.Equal(0.5f, semantic.RangeStep);
		Assert.True((semantic.SupportedActions & ESemanticAction.SetValue) != 0);
	}
}

/// <summary>ComboBox managed descriptors, typed events, JSON authoring, and native interaction.</summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // Uses the single-threaded View3d singleton via UiTestDevice
public sealed class TestUiComboBox
{
	/// <summary>Managed descriptors snapshot all item and selection fields and expose the shared numeric proposal accessor.</summary>
	[Test]
	public void DescriptorAndEventShape()
	{
		// Snapshot the descriptor, then verify the public typed proposal contract.
		var combo = new UiControlDesc
		{
			Id = new ControlId(2),
			ParentId = new ControlId(1),
			Type = EControlType.ComboBox,
			Items = new[] { "Alpha", "Beta", "Gamma" },
			SelectedIndex = 1,
			MaxVisibleItems = 2,
		};
		var clone = combo.DeepClone();
		var builder = new UiTransactionBuilder().Upsert(combo);
		combo.Items = new[] { "Changed" };
		combo.SelectedIndex = 0;
		combo.MaxVisibleItems = 1;
		Assert.Equal(new[] { "Alpha", "Beta", "Gamma" }, clone.Items);
		Assert.Equal(0U, builder.DebugControls[0].m_combo_item_offset);
		Assert.Equal(3U, builder.DebugControls[0].m_combo_item_count);
		Assert.Equal(1, builder.DebugControls[0].m_selected_index);
		Assert.Equal(2U, builder.DebugControls[0].m_max_visible_items);

		var proposal = new UiEvent(new ControlId(2), EEventKind.ValueChangeProposed, 3, 9, 0, string.Empty, true, 2.0);
		Assert.True(proposal.HasNumericValue);
		Assert.Equal(2.0, proposal.NumericValue);
		Assert.Equal(2.0, proposal.ProposedValue);
	}

	/// <summary>ComboBox JSON round-trips canonically and rejects invalid item-selection relationships at the authoring boundary.</summary>
	[Test]
	public void JsonRoundTripAndValidation()
	{
		// Round-trip a list longer than the visible row count before exercising invalid relationships.
		const string json = """
			{"schema_version":3,"tree":[{"id":1,"type":"Root","children":[
			  {"id":2,"type":"ComboBox","items":["Alpha","Beta","Gamma","Delta"],"selected_index":1,"max_visible_items":3,"focusable":true,"layout":{"width":160,"height":28}}
			]}]}
			""";
		var document = UiDocument.Parse(json);
		var canonical = document.Serialize();
		var parsed = UiDocument.Parse(canonical);
		var combo = parsed.Controls[1];
		Assert.Equal(EControlType.ComboBox, combo.Type);
		Assert.Equal(new[] { "Alpha", "Beta", "Gamma", "Delta" }, combo.Items);
		Assert.Equal(1, combo.SelectedIndex);
		Assert.Equal(3U, combo.MaxVisibleItems);
		Assert.Equal(4U, parsed.ToTransactionBuilder().DebugControls[1].m_combo_item_count);
		foreach (var replacement in new[]
		{
			"\"items\":[\"Alpha\",\"Beta\",\"Gamma\",\"Delta\"],\"selected_index\":4,\"max_visible_items\":3",
			"\"items\":[\"Alpha\",\"Beta\",\"Gamma\",\"Delta\"],\"selected_index\":-2,\"max_visible_items\":3",
			"\"items\":[\"Alpha\",\"Beta\",\"Gamma\",\"Delta\"],\"selected_index\":1,\"max_visible_items\":0",
		})
		{
			Assert.Throws<UiJsonException>(() => UiDocument.Parse(json.Replace("\"items\":[\"Alpha\",\"Beta\",\"Gamma\",\"Delta\"],\"selected_index\":1,\"max_visible_items\":3", replacement)));
		}
	}

	/// <summary>A live managed context receives an item-index proposal and keeps accepted semantics authoritative until reconciliation.</summary>
	[Test]
	public void NativeProposalAndReconciliation()
	{
		// Skip only when the environment cannot create the native D3D12-backed context.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root };
		var combo = new UiControlDesc
		{
			Id = new ControlId(2),
			ParentId = root.Id,
			Type = EControlType.ComboBox,
			Focusable = true,
			Items = new[] { "Alpha", "Beta", "Gamma", "Delta" },
			SelectedIndex = 1,
			MaxVisibleItems = 3,
			Layout = new UiLayoutParams { Width = 160, Height = 28, HAlign = EHAlign.Left, VAlign = EVAlign.Top },
		};
		new UiTransactionBuilder().Upsert(root).Upsert(combo).Apply(context, 0, 1);
		context.Update(new ViewportState(220, 120, 220, 120, 0, 0, 220, 120, 96, 0));
		context.InjectInput(NormalizedInput.PointerButtonDown(10, 10, EPointerButton.Left, EPointerButtonMask.Left, EInputModifier.None, time_ms: 0));
		context.InjectInput(NormalizedInput.PointerButtonDown(10, 84, EPointerButton.Left, EPointerButtonMask.Left, EInputModifier.None, time_ms: 1));
		var proposal = Array.Find(context.DrainEvents(), x => x.Kind == EEventKind.ValueChangeProposed);
		Assert.True(proposal != null);
		Assert.Equal(2.0, proposal!.ProposedValue);
		Assert.Equal("Beta", Array.Find(context.CaptureSemantics(), x => x.Id == combo.Id)!.Value);

		combo.SelectedIndex = (int)proposal.ProposedValue;
		new UiTransactionBuilder().Upsert(combo).Apply(context, 1, 2);
		context.Update(new ViewportState(220, 120, 220, 120, 0, 0, 220, 120, 96, 1));
		var semantic = Array.Find(context.CaptureSemantics(), x => x.Id == combo.Id)!;
		Assert.Equal("Gamma", semantic.Value);
		Assert.True((semantic.SupportedActions & ESemanticAction.ExpandCollapse) != 0);
	}
}

/// <summary>
/// Lazily acquires a live D3D12 device lease (via View3d) for the small subset of tests below that need a real native
/// View3DUI context. Mirrors LDraw.Builder's View3dValidator: initialisation is attempted at most once per process, and
/// any failure - most commonly no GPU being available in the current environment - degrades to "unavailable" so those
/// tests skip cleanly rather than failing the whole run.
/// </summary>
internal static class UiTestDevice
{
	private static bool s_attempted;
	private static View3d? s_view3d;
	private static DeviceLease? s_lease;

	/// <summary>A shared device lease to pass to UiRuntime.CreateContext, or null if no live D3D12 device is available here.</summary>
	public static DeviceLease? Lease
	{
		get
		{
			if (!s_attempted)
			{
				s_attempted = true;
				s_lease = TryAcquire();
			}
			return s_lease;
		}
	}

	/// <summary>Locate the repo root, load view3d-12.dll and its dxcompiler.dll dependency, and acquire a device lease. Returns null on any failure.</summary>
	private static DeviceLease? TryAcquire()
	{
		try
		{
			// Walk up from the test assembly's directory to the repo root, identified by Directory.Build.props.
			var dir = Path.GetDirectoryName(typeof(UiTestDevice).Assembly.Location);
			for (; dir != null; dir = Path.GetDirectoryName(dir))
			{
				if (File.Exists(Path.Combine(dir, "Directory.Build.props")))
					break;
			}
			if (dir == null)
				return null;

			// view3d-12.dll depends on dxcompiler.dll, which lives alongside its own build output rather than under /lib.
			var platform = Environment.Is64BitProcess ? "x64" : "x86";
			var config = Util.IsDebug ? "Debug" : "Release";
			var dxc_dir = Path.Combine(dir, "obj", "view3d-12", platform, config, "lib", platform);
			if (Directory.Exists(dxc_dir))
				Kernel32.AddDllDirectory(dxc_dir);

			if (!View3d.LoadDll(dir + @"\lib\$(platform)\$(config)", throw_if_missing: false))
				return null;

			s_view3d = View3d.Create();
			return s_view3d.AcquireDeviceLease();
		}
		catch
		{
			return null;
		}
	}
}

/// <summary>Validates the managed/native ABI mirror and the native status-to-exception mapping; neither needs a live device.</summary>
[TestFixture]
public sealed class TestUiAbi
{
	/// <summary>Every wire structure discoverable through View3DUI_StructSize must match its managed mirror's size, and the two reported API versions must agree.</summary>
	[Test]
	public void Layout()
	{
		Native.EnsureLoaded();
		Assert.Equal(Native.ApiVersion, Native.View3DUI_ApiVersion());
		Assert.Equal(60, Marshal.OffsetOf<Native.ControlDesc>(nameof(Native.ControlDesc.m_visibility)).ToInt32());
		Assert.Equal(64, Marshal.OffsetOf<Native.ControlDesc>(nameof(Native.ControlDesc.m_focusable)).ToInt32());
		AssertNativeSize(EStructId.Config, Marshal.SizeOf<Native.Config>());
		AssertNativeSize(EStructId.Transaction, Marshal.SizeOf<Native.Transaction>());
		AssertNativeSize(EStructId.Operation, Marshal.SizeOf<Native.Operation>());
		AssertNativeSize(EStructId.Control, Marshal.SizeOf<Native.ControlDesc>());
		AssertNativeSize(EStructId.Resource, Marshal.SizeOf<Native.ResourceDesc>());
		AssertNativeSize(EStructId.Style, Marshal.SizeOf<Native.StyleDesc>());
		AssertNativeSize(EStructId.Template, Marshal.SizeOf<Native.TemplateDesc>());
		AssertNativeSize(EStructId.NormalizedInput, Marshal.SizeOf<NormalizedInput>());
		AssertNativeSize(EStructId.ViewportState, Marshal.SizeOf<ViewportState>());
		AssertNativeSize(EStructId.Event, Marshal.SizeOf<Native.Event>());
		AssertNativeSize(EStructId.SemanticNode, Marshal.SizeOf<Native.SemanticNode>());
		AssertNativeSize(EStructId.Diagnostics, Marshal.SizeOf<UiDiagnostics>());
		AssertNativeSize(EStructId.HostBridgeVersion, Marshal.SizeOf<Native.HostBridgeVersion>());
		AssertNativeSize(EStructId.HostPassContext, Marshal.SizeOf<Native.HostPassContext>());
		AssertNativeSize(EStructId.InputTextPayload, Marshal.SizeOf<Native.InputTextPayload>());
		AssertNativeSize(EStructId.ComboBoxItem, Marshal.SizeOf<Native.ComboBoxItem>());

		// Nested wire types have no StructSize id, so check them against the native static_assert sizes in types.h
		Assert.Equal(64, Marshal.SizeOf<ImageBrush>());
		Assert.Equal(40, Marshal.SizeOf<TickParams>());
		Assert.Equal(80, Marshal.SizeOf<Native.TemplatePart>());
		Assert.Equal(8, Marshal.OffsetOf<Native.TemplatePart>(nameof(Native.TemplatePart.m_style_id)).ToInt32());
		Assert.Equal(40, Marshal.OffsetOf<Native.TemplatePart>(nameof(Native.TemplatePart.m_ticks)).ToInt32());
		Assert.Equal(80, Marshal.OffsetOf<StyleVisual>(nameof(StyleVisual.m_image)).ToInt32());
		Assert.Equal(Marshal.OffsetOf<Native.ControlDesc>(nameof(Native.ControlDesc.m_max_visible_items)).ToInt32() + 4, Marshal.OffsetOf<Native.ControlDesc>(nameof(Native.ControlDesc.m_orientation)).ToInt32());
		Assert.Equal(Marshal.OffsetOf<Native.ControlDesc>(nameof(Native.ControlDesc.m_orientation)).ToInt32() + 4, Marshal.OffsetOf<Native.ControlDesc>(nameof(Native.ControlDesc.m_text_align)).ToInt32());

		// Constructing a runtime independently re-verifies the same complete EStructId set through its own VerifyStructLayout pass.
		using var runtime = new UiRuntime();
	}

	/// <summary>A non-Success native status must surface from Native.Check as a View3dUiException carrying that same status.</summary>
	[Test]
	public void StatusMapsToException()
	{
		Native.EnsureLoaded();
		ExpectStatus(EStatus.AbiMismatch, () => Native.Check(EStatus.AbiMismatch));
		ExpectStatus(EStatus.InvalidArgument, () => Native.Check(EStatus.InvalidArgument));
	}

	/// <summary>Compare one managed wire-structure mirror's size against native ABI discovery for 'struct_id'.</summary>
	private static void AssertNativeSize(EStructId struct_id, int managed_size)
	{
		Native.Check(Native.View3DUI_StructSize(struct_id, out var native_size));
		Assert.Equal((uint)managed_size, native_size);
	}

	/// <summary>Require 'action' to throw a View3dUiException whose Status equals 'expected'.</summary>
	private static void ExpectStatus(EStatus expected, Action action)
	{
		try
		{
			action();
			throw new UnitTestException($"Expected native status {expected}.");
		}
		catch (View3dUiException ex)
		{
			Assert.Equal(expected, ex.Status);
		}
	}
}

/// <summary>Validates value semantics for stable ids, value descriptors, and closed-vocabulary bounds checks; none of this requires a native call.</summary>
[TestFixture]
public sealed class TestUiValueSemantics
{
	/// <summary>Stable ids compare by value, expose a "None" sentinel, and are otherwise process-opaque.</summary>
	[Test]
	public void StableIds()
	{
		Assert.True(ControlId.None.IsNone);
		Assert.False(new ControlId(1).IsNone);
		Assert.Equal(new ControlId(7), new ControlId(7));
		Assert.NotEqual(new ControlId(7), new ControlId(8));
		Assert.True(new ControlId(7) == new ControlId(7));
		Assert.True(new ControlId(7) != new ControlId(8));

		Assert.True(ResourceId.None.IsNone);
		Assert.True(StyleId.None.IsNone);
		Assert.True(TemplateId.None.IsNone);
		Assert.Equal(new ResourceId(3), new ResourceId(3));
		Assert.Equal(new StyleId(4), new StyleId(4));
		Assert.Equal(new TemplateId(5), new TemplateId(5));
	}

	/// <summary>Value structs (Vec3, Colour, StyleVisual, TransitionDesc) compare structurally, including their nested fields.</summary>
	[Test]
	public void ValueStructs()
	{
		Assert.Equal(new Vec3(1, 2, 3), new Vec3(1, 2, 3));
		Assert.NotEqual(new Vec3(1, 2, 3), new Vec3(1, 2, 4));
		Assert.Equal(Vec3.Zero, new Vec3(0, 0, 0));

		Assert.Equal(new Colour(1, 0, 0, 1), new Colour(1, 0, 0, 1));
		Assert.NotEqual(new Colour(1, 0, 0, 1), new Colour(0, 1, 0, 1));

		var visual_a = new StyleVisual(new Colour(1, 0, 0, 1), new Colour(0, 0, 0, 1), border_thickness: 2, corner_radius: 4, opacity: 0.5f);
		var visual_b = new StyleVisual(new Colour(1, 0, 0, 1), new Colour(0, 0, 0, 1), border_thickness: 2, corner_radius: 4, opacity: 0.5f);
		Assert.Equal(visual_a, visual_b);
		Assert.NotEqual(visual_a, new StyleVisual(new Colour(1, 0, 0, 1)));

		Assert.Equal(TransitionDesc.None, new TransitionDesc(0, EEasing.Linear));
		Assert.NotEqual(new TransitionDesc(100, EEasing.Linear), new TransitionDesc(100, EEasing.EaseInOut));
	}

	/// <summary>UiStyleDesc rejects a channel outside the closed EStateChannel vocabulary; a valid channel round-trips its visual/transition.</summary>
	[Test]
	public void StyleChannelBounds()
	{
		var style = new UiStyleDesc { Id = new StyleId(1) };
		Assert.Throws<ArgumentOutOfRangeException>(() => style.GetVisual((EStateChannel)(-1)));
		Assert.Throws<ArgumentOutOfRangeException>(() => style.GetVisual(EStateChannel.Count));
		Assert.Throws<ArgumentOutOfRangeException>(() => style.SetVisual(EStateChannel.Count, default));

		var visual = new StyleVisual(new Colour(0.2f, 0.4f, 0.6f, 1f));
		style.SetVisual(EStateChannel.Hover, visual);
		Assert.Equal(visual, style.GetVisual(EStateChannel.Hover));

		var transition = new TransitionDesc(250, EEasing.EaseInOut);
		style.SetTransition(EStateChannel.Hover, transition);
		Assert.Equal(transition, style.GetTransition(EStateChannel.Hover));
	}

	/// <summary>UiTemplateDesc.AddPart throws once MaxParts parts have already been added, matching the native VIEW3D_UI_MAX_TEMPLATE_PARTS cap.</summary>
	[Test]
	public void TemplatePartCap()
	{
		var template = new UiTemplateDesc { Id = new TemplateId(1), AppliesTo = EControlType.Button };
		for (var i = 0; i != UiTemplateDesc.MaxParts; ++i)
			template.AddPart(new UiTemplatePart(ETemplatePart.Ticks));

		Assert.Equal(UiTemplateDesc.MaxParts, template.Parts.Count);
		Assert.Throws<InvalidOperationException>(() => template.AddPart(new UiTemplatePart(ETemplatePart.Ticks)));
	}
}

/// <summary>
/// Proves that UiTransactionBuilder.Upsert/AddResource/AddStyle/AddTemplate snapshot every field of the descriptor they
/// are given immediately, so mutating the caller's descriptor instance afterward can never change what has already been
/// queued into the builder. None of this requires a native call.
/// </summary>
[TestFixture]
public sealed class TestUiDescriptorSnapshotSemantics
{
	/// <summary>Reusing a builder starts fresh byte and item ranges without allocating on repeated changes.</summary>
	[Test]
	public void ResetReusesTransactionStorage()
	{
		// Seed every descriptor list and a longer text blob than the next transaction needs.
		var control = new UiControlDesc { Id = new ControlId(2), Type = EControlType.ComboBox, Text = "a longer initial string", Items = new[] { "α", "β" } };
		var children = new[] { control.Id };
		var builder = new UiTransactionBuilder().AddResource(new UiResourceDesc()).AddStyle(new UiStyleDesc()).AddTemplate(new UiTemplateDesc()).Upsert(control).Reorder(new ControlId(1), children);
		builder.Reset();
		Assert.Equal(0, builder.DebugControls.Count);
		Assert.Equal(0, builder.DebugResources.Count);
		Assert.Equal(0, builder.DebugStyles.Count);
		Assert.Equal(0, builder.DebugTemplates.Count);

		// UTF-8 offsets count bytes, not UTF-16 code units, and start at zero after reset.
		control.Text = "é🌱";
		control.Name = "next";
		builder.Upsert(control);
		var queued = builder.DebugControls[0];
		Assert.Equal(0U, queued.m_text_offset);
		Assert.Equal(6U, queued.m_name_offset);
		Assert.Equal(0U, queued.m_combo_item_offset);
		Assert.Equal(control.Text, builder.DebugDecodeBlobText(queued.m_text_offset, queued.m_text_length));
		Assert.Equal(control.Name, builder.DebugDecodeBlobText(queued.m_name_offset, queued.m_name_length));

#if NET5_0_OR_GREATER
		// Include interface-backed child and item lists in the warmed allocation window.
		var parent = new ControlId(1);
		builder.Reset().Upsert(control).Reorder(parent, children);
		var before = GC.GetAllocatedBytesForCurrentThread();
		for (var i = 0; i != 32; ++i)
			builder.Reset().Upsert(control).Reorder(parent, children);

		// Keep the assertion itself outside the measurement.
		var allocated = GC.GetAllocatedBytesForCurrentThread() - before;
		Assert.Equal(0L, allocated);
#endif
	}

	/// <summary>All three visibility states retain their typed value in a snapshot, with Visible as the default.</summary>
	[Test]
	public void VisibilitySnapshotsAreTypedAndValidated()
	{
		Assert.Equal(EVisibility.Visible, new UiControlDesc().Visibility);
		foreach (var visibility in new[] { EVisibility.Visible, EVisibility.Hidden, EVisibility.Collapsed })
		{
			var control = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root, Visibility = visibility };
			var builder = new UiTransactionBuilder().Upsert(control);
			control.Visibility = EVisibility.Visible;
			Assert.Equal(visibility, builder.DebugControls[0].m_visibility);
			Assert.Equal(Native.StructVersion, builder.DebugControls[0].m_header.m_version);
		}

		// A failed upsert must not leave a partially packed control behind.
		var rejected = new UiTransactionBuilder();
		Assert.Throws<ArgumentOutOfRangeException>(() => rejected.Upsert(new UiControlDesc { Visibility = (EVisibility)(-1) }));
		Assert.Throws<ArgumentOutOfRangeException>(() => rejected.Upsert(new UiControlDesc { Visibility = (EVisibility)3 }));
		Assert.Equal(0, rejected.DebugControls.Count);
	}

	/// <summary>Mutating a UiControlDesc (including its nested Layout/World) after Upsert must not change the already-queued native snapshot.</summary>
	[Test]
	public void ControlMutationAfterUpsertDoesNotAffectQueuedTransaction()
	{
		var control = new UiControlDesc
		{
			Id = new ControlId(1),
			Type = EControlType.Button,
			Text = "Original",
			Enabled = true,
			Layout = new UiLayoutParams { Width = 10, Height = 20 },
			World = new UiWorldRootParams { Anchor = new Vec3(1, 2, 3) },
		};

		var builder = new UiTransactionBuilder();
		builder.Upsert(control);

		// Mutate every field the snapshot copied, including through the nested Layout/World records.
		control.Text = "Mutated";
		control.Enabled = false;
		control.Layout.Width = 999;
		control.World.Anchor = new Vec3(9, 9, 9);

		var snapshot = builder.DebugControls[0];
		Assert.Equal(1, snapshot.m_enabled);
		Assert.Equal(10f, snapshot.m_layout.m_width);
		Assert.Equal(new Vec3(1, 2, 3), snapshot.m_world.m_anchor);
		Assert.Equal("Original", builder.DebugDecodeBlobText(snapshot.m_text_offset, snapshot.m_text_length));
	}

	/// <summary>Mutating a UiResourceDesc after AddResource must not change the already-queued native snapshot.</summary>
	[Test]
	public void ResourceMutationAfterAddDoesNotAffectQueuedTransaction()
	{
		var resource = new UiResourceDesc { Id = new ResourceId(1), Kind = EResourceKind.Font, Name = "Original", FontSize = 12 };

		var builder = new UiTransactionBuilder();
		builder.AddResource(resource);

		resource.Name = "Mutated";
		resource.FontSize = 999;

		var snapshot = builder.DebugResources[0];
		Assert.Equal(12f, snapshot.m_font_size);
		Assert.Equal("Original", builder.DebugDecodeBlobText(snapshot.m_name_offset, snapshot.m_name_length));
	}

	/// <summary>Mutating a UiStyleDesc (via SetVisual/SetTransition) after AddStyle must not change the already-queued native snapshot.</summary>
	[Test]
	public void StyleMutationAfterAddDoesNotAffectQueuedTransaction()
	{
		var style = new UiStyleDesc { Id = new StyleId(1) };
		style.SetVisual(EStateChannel.Normal, new StyleVisual(new Colour(1, 0, 0, 1)));

		var builder = new UiTransactionBuilder();
		builder.AddStyle(style);

		style.SetVisual(EStateChannel.Normal, new StyleVisual(new Colour(0, 1, 0, 1)));

		var snapshot = builder.DebugStyles[0];
		Assert.Equal(new Colour(1, 0, 0, 1), snapshot.GetVisual((int)EStateChannel.Normal).m_fill);
	}

	/// <summary>Appending a new part to a UiTemplateDesc after AddTemplate must not change the already-queued native snapshot's part count.</summary>
	[Test]
	public void TemplateMutationAfterAddDoesNotAffectQueuedTransaction()
	{
		var template = new UiTemplateDesc { Id = new TemplateId(1), AppliesTo = EControlType.Button };
		template.AddPart(new UiTemplatePart(ETemplatePart.Background));

		var builder = new UiTransactionBuilder();
		builder.AddTemplate(template);

		template.AddPart(new UiTemplatePart(ETemplatePart.Text));

		var snapshot = builder.DebugTemplates[0];
		Assert.Equal(1u, snapshot.m_part_count);
	}

	/// <summary>Image resources, image brushes, role template parts with ticks, and orientation pack every field into the native wire structures.</summary>
	[Test]
	public void ImageSkinFieldsPack()
	{
		// An image resource carries the texture handle and pixel size unchanged
		var resource = new UiResourceDesc { Id = new ResourceId(5), Kind = EResourceKind.Image, Texture = new IntPtr(0x1234), ImageWidth = 64, ImageHeight = 32 };

		// A style whose normal state draws a nine-sliced, tinted sub-rectangle of that image
		var brush = new ImageBrush(new ResourceId(5), new Rect(0, 0, 32, 16), 4, 5, 6, 7, 2, new Colour(1, 0.5f, 0.25f, 1));
		var style = new UiStyleDesc { Id = new StyleId(1) };
		style.SetVisual(EStateChannel.Normal, new StyleVisual(Colour.TransparentBlack, image: brush));

		// A vertical slider template with track, thumb, and labelled ticks
		var ticks = new TickParams(0.25f, 2, 8, 4, 1, EAnchorPoint.Max, new ResourceId(6), 1, 3);
		var template = new UiTemplateDesc { Id = new TemplateId(1), AppliesTo = EControlType.Slider };
		template.AddPart(new UiTemplatePart(ETemplatePart.Track, new StyleId(1), margin_left: 2, margin_right: 2, width: 6));
		template.AddPart(new UiTemplatePart(ETemplatePart.Thumb, new StyleId(1), width: 20, height: 12));
		template.AddPart(new UiTemplatePart(ETemplatePart.Ticks, ticks: ticks));
		var control = new UiControlDesc { Id = new ControlId(2), Type = EControlType.Slider, Orientation = EOrientation.Vertical };

		var builder = new UiTransactionBuilder().AddResource(resource).AddStyle(style).AddTemplate(template).Upsert(control);

		// Check the packed resource
		var packed_resource = builder.DebugResources[0];
		Assert.Equal(0x1234UL, packed_resource.m_texture);
		Assert.Equal(64U, packed_resource.m_image_width);
		Assert.Equal(32U, packed_resource.m_image_height);

		// Check the packed style, template parts, and control
		Assert.Equal(brush, builder.DebugStyles[0].GetVisual((int)EStateChannel.Normal).m_image);
		var packed_template = builder.DebugTemplates[0];
		Assert.Equal(3U, packed_template.m_part_count);
		Assert.Equal(ETemplatePart.Track, packed_template.GetPart(0).m_role);
		Assert.Equal(new StyleId(1), packed_template.GetPart(0).m_style_id);
		Assert.Equal(6f, packed_template.GetPart(0).m_width);
		Assert.Equal(ETemplatePart.Thumb, packed_template.GetPart(1).m_role);
		Assert.Equal(12f, packed_template.GetPart(1).m_height);
		Assert.Equal(ETemplatePart.Ticks, packed_template.GetPart(2).m_role);
		Assert.Equal(ticks, packed_template.GetPart(2).m_ticks);
		Assert.Equal(EOrientation.Vertical, builder.DebugControls[0].m_orientation);
	}
}

/// <summary>Validates UiEvent/UiSemanticNode as plain decoded data records, independent of any native decode.</summary>
[TestFixture]
public sealed class TestUiEventsAndSemantics
{
	/// <summary>A UiEvent exposes exactly the fields the native Event ABI carries, unchanged.</summary>
	[Test]
	public void EventRoundTrips()
	{
		var evt = new UiEvent(new ControlId(11), EEventKind.CommandInvoked, accepted_revision: 3, sequence: 42, edit_generation: 2, payload: "clicked");
		Assert.Equal(new ControlId(11), evt.ControlId);
		Assert.Equal(EEventKind.CommandInvoked, evt.Kind);
		Assert.Equal(3UL, evt.AcceptedRevision);
		Assert.Equal(42UL, evt.Sequence);
		Assert.Equal(2U, evt.EditGeneration);
		Assert.Equal("clicked", evt.Payload);
	}

	/// <summary>A UiSemanticNode exposes exactly the fields the native SemanticNode ABI carries, unchanged.</summary>
	[Test]
	public void SemanticNodeRoundTrips()
	{
		var bounds = new Rect(1, 2, 100, 30);
		var text_flags = ESemanticTextFlag.HasCaret | ESemanticTextFlag.HasSelection | ESemanticTextFlag.Composing;
		var node = new UiSemanticNode(new ControlId(2), new ControlId(1), EControlType.Button, "OkButton", "Confirms the dialog", "OK",
			ESemanticState.Enabled | ESemanticState.Visible | ESemanticState.Focusable, ESemanticAction.Invoke | ESemanticAction.Focus | ESemanticAction.SetSelection,
			text_flags, caret: 2, selection_start: 0, selection_end: 2, composition_start: 1, composition_length: 1, value_grapheme_count: 2,
			bounds, accepted_revision: 5, semantic_sequence: 9, progress_value: 0, is_indeterminate: false);

		Assert.Equal(new ControlId(2), node.Id);
		Assert.Equal(new ControlId(1), node.ParentId);
		Assert.Equal(EControlType.Button, node.Role);
		Assert.Equal("OkButton", node.Name);
		Assert.Equal("Confirms the dialog", node.Description);
		Assert.Equal("OK", node.Value);
		Assert.Equal(ESemanticState.Enabled | ESemanticState.Visible | ESemanticState.Focusable, node.State);
		Assert.Equal(ESemanticAction.Invoke | ESemanticAction.Focus | ESemanticAction.SetSelection, node.SupportedActions);
		Assert.Equal(text_flags, node.TextFlags);
		Assert.Equal(2U, node.Caret);
		Assert.Equal(0U, node.SelectionStart);
		Assert.Equal(2U, node.SelectionEnd);
		Assert.Equal(1U, node.CompositionStart);
		Assert.Equal(1U, node.CompositionLength);
		Assert.Equal(2U, node.ValueGraphemeCount);
		Assert.Equal(bounds, node.Bounds);
		Assert.Equal(5UL, node.AcceptedRevision);
		Assert.Equal(9UL, node.SemanticSequence);
	}
}

/// <summary>Validates owner-thread affinity for UiRuntime; none of this requires a live device since EnsureOwner runs before any device access.</summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // Uses the single-threaded View3d singleton via UiTestDevice
public sealed class TestUiLifecycle
{
	/// <summary>CreateContext and Dispose must reject a call from any OS thread other than the one that constructed the runtime.</summary>
	[Test]
	public void RuntimeThreadAffinity()
	{
		using var runtime = new UiRuntime();

		Exception? create_error = null;
		var create_thread = new Thread(() =>
		{
			try { runtime.CreateContext(); }
			catch (Exception ex) { create_error = ex; }
		});
		create_thread.Start();
		create_thread.Join();
		Assert.Equal(typeof(InvalidOperationException), create_error?.GetType());

		Exception? dispose_error = null;
		var dispose_thread = new Thread(() =>
		{
			try { runtime.Dispose(); }
			catch (Exception ex) { dispose_error = ex; }
		});
		dispose_thread.Start();
		dispose_thread.Join();
		Assert.Equal(typeof(InvalidOperationException), dispose_error?.GetType());
	}

	/// <summary>
	/// A forgotten (never-Disposed) UiRuntime's SafeHandle finalizer must not leak the process-level native runtime
	/// token even when View3DUI_Shutdown fails. Invoke the private RuntimeHandle.ReleaseHandle override directly via
	/// reflection - simulating exactly what the GC finalizer thread does - while a context is still alive, so
	/// View3DUI_Shutdown is guaranteed to report ResourceInUse and ReleaseHandle's View3DUI_ContextAbandon fallback
	/// must run instead.
	/// </summary>
	[Test]
	public void ForgottenRuntimeFallsBackToContextAbandon()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip - View3DUI_ContextCreate requires one.

		var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);
		Assert.False(context.IsDisposed);

		var runtime_field = typeof(UiRuntime).GetField("m_runtime", BindingFlags.NonPublic | BindingFlags.Instance);
		var runtime_handle = runtime_field?.GetValue(runtime) as SafeHandle;
		Assert.True(runtime_handle != null);

		var release_method = runtime_handle!.GetType().GetMethod("ReleaseHandle", BindingFlags.NonPublic | BindingFlags.Instance);
		Assert.True(release_method != null);

		var released = (bool)release_method!.Invoke(runtime_handle, null)!;
		Assert.True(released);

		// If the fallback had not run, the process-level singleton would still hold this forgotten runtime's live
		// context, and a fresh independent runtime/context pair would either fail or silently reuse leaked state.
		using var fresh_runtime = new UiRuntime();
		using var fresh_context = fresh_runtime.CreateContext(device: lease);
		Assert.False(fresh_context.IsDisposed);
	}
}

/// <summary>
/// Exercises a full UiContext lifecycle against a live native context: transaction construction/application, revision
/// rejection, viewport update, event drain, semantic capture, and disposal. Each test skips cleanly (returns without
/// asserting anything) when no live D3D12 device is available via UiTestDevice.Lease in the current environment.
/// </summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // Uses the single-threaded View3d singleton via UiTestDevice
public sealed class TestUiContext
{
	/// <summary>Apply a hand-built transaction, then exercise revision rejection, viewport update, event drain, semantic capture, and disposal.</summary>
	[Test]
	public void CreateApplyDrainDispose()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip.

		using var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);

		var root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root };
		var button = new UiControlDesc
		{
			Id = new ControlId(2),
			ParentId = new ControlId(1),
			Type = EControlType.Button,
			Text = "OK",
			Name = "OkButton",
			Focusable = true,
			Layout = new UiLayoutParams { Width = 100, Height = 30 },
		};

		var builder = new UiTransactionBuilder();
		builder.Upsert(root).Upsert(button);
		builder.Apply(context, base_revision: 0, revision: 1);

		var diagnostics = context.GetDiagnostics();
		Assert.Equal(2U, diagnostics.m_control_count);
		Assert.Equal(1UL, diagnostics.m_accepted_revision);

		// Re-applying the same builder with a now-stale base_revision must be rejected atomically, leaving the accepted revision unchanged.
		ExpectStatus(EStatus.StaleRevision, () => builder.Apply(context, base_revision: 0, revision: 1));

		// A requested revision that is not exactly base_revision + 1 is rejected as malformed, independent of staleness.
		ExpectStatus(EStatus.InvalidArgument, () => builder.Apply(context, base_revision: 1, revision: 5));

		var diagnostics_after_rejections = context.GetDiagnostics();
		Assert.Equal(1UL, diagnostics_after_rejections.m_accepted_revision);
		Assert.True(diagnostics_after_rejections.m_rejected_revision_attempts >= 2);

		context.Update(new ViewportState(800, 600, 800, 600, 0, 0, 800, 600, 96f, 0.0));

		var semantics = context.CaptureSemantics();
		Assert.Equal(2, semantics.Length);
		var button_semantics = Array.Find(semantics, n => n.Id == new ControlId(2));
		Assert.NotNull(button_semantics);
		Assert.Equal("OkButton", button_semantics!.Name);
		Assert.Equal(EControlType.Button, button_semantics.Role);
		Assert.Equal(new ControlId(1), button_semantics.ParentId);

		// No input was ever injected, so a deterministic frame must raise no events.
		Assert.Equal(0, context.DrainEvents().Length);

		// A smaller transaction must not replay the previous upserts or expose old nodes in the borrowed view.
		builder.Reset().Remove(button.Id).Apply(context, 1, 2);
		context.Update(new ViewportState(800, 600, 800, 600, 0, 0, 800, 600, 96f, 1.0));
		var view = context.CaptureSemanticView();
		Assert.Equal(1, view.Length);
		Assert.Equal(root.Id, view[0].Id);
		Assert.Equal("OkButton", button_semantics.Name);

		// Measure a slice after a longer string so stale bytes would change the width.
		var width = context.MeasureText(default, "OK").m_x;
		context.MeasureText(default, "a much longer string");
		Assert.Equal(width, context.MeasureText(default, "_OK_".AsSpan(1, 2)).m_x);

		context.Dispose();
		Assert.True(context.IsDisposed);
		Assert.Throws<ObjectDisposedException>(() => context.GetDiagnostics());
	}

	/// <summary>A JSON image skin applies to a live context once its texture key resolves to a real View3D texture.</summary>
	[Test]
	public void ImageSkinAppliesWithTexture()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip.

		// Resolve the document's texture key to a small texture owned by this test
		const string json = @"{
			""schema_version"": 3,
			""resources"": [ { ""id"": 1, ""kind"": ""Image"", ""texture"": ""skin"" } ],
			""styles"": [ { ""id"": 1, ""states"": { ""normal"": { ""visual"": { ""image"": { ""image_id"": 1, ""slice_left"": 2, ""slice_top"": 2, ""slice_right"": 2, ""slice_bottom"": 2 } } } } } ],
			""templates"": [ { ""id"": 1, ""applies_to"": ""Slider"", ""parts"": [
				{ ""role"": ""Track"", ""style_id"": 1, ""width"": 6 },
				{ ""role"": ""Thumb"", ""style_id"": 1, ""width"": 20, ""height"": 12 },
				{ ""role"": ""Ticks"", ""ticks"": { ""interval"": 0.25, ""major_length"": 8, ""thickness"": 1 } }
			] } ],
			""tree"": [ { ""id"": 1, ""type"": ""Root"", ""children"": [
				{ ""id"": 2, ""type"": ""Slider"", ""style_id"": 1, ""template_id"": 1, ""orientation"": ""Vertical"", ""layout"": { ""width"": 40, ""height"": 200 } }
			] } ]
		}";
		using var texture = new View3d.Texture(8, 8, new View3d.TextureOptions(mips: 1, has_alpha: true, dbg_name: "UiImageSkin"));

		var builder = UiDocument.Parse(json).ToTransactionBuilder(key => key == "skin" ? texture : null);
		Assert.Equal(unchecked((ulong)texture.Handle.ToInt64()), builder.DebugResources[0].m_texture);
		Assert.Equal(8U, builder.DebugResources[0].m_image_width);

		// The native context accepts the image resource and template
		using var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);
		try
		{
			builder.Apply(context, base_revision: 0, revision: 1);
			Assert.Equal(1UL, context.GetDiagnostics().m_accepted_revision);
		}
		finally
		{
			context.Dispose();
		}
	}

	/// <summary>A transaction built from a parsed UiDocument must be accepted identically to an equivalent hand-built transaction.</summary>
	[Test]
	public void JsonTransactionAppliesIdentically()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip.

		const string json = @"{
			""schema_version"": 3,
			""tree"": [
				{ ""id"": 1, ""type"": ""Root"", ""children"": [
					{ ""id"": 2, ""type"": ""Button"", ""text"": ""OK"", ""name"": ""OkButton"", ""focusable"": true,
					  ""layout"": { ""width"": 100, ""height"": 30 } }
				] }
			]
		}";

		using var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);
		try
		{
			UiDocument.Parse(json).ToTransactionBuilder().Apply(context, base_revision: 0, revision: 1);

			var diagnostics = context.GetDiagnostics();
			Assert.Equal(2U, diagnostics.m_control_count);
			Assert.Equal(1UL, diagnostics.m_accepted_revision);

			// The semantic snapshot only reflects the tree as of the most recent Update() call.
			context.Update(new ViewportState(800, 600, 800, 600, 0, 0, 800, 600, 96f, 0.0));
			var semantics = context.CaptureSemantics();
			Assert.Equal(2, semantics.Length);
		}
		finally
		{
			context.Dispose();
		}
	}

	/// <summary>
	/// Drives a full IME composition lifecycle (CompositionStart -> CompositionUpdate -> CompositionCommit) against a live
	/// focused TextBox, proving both the mid-composition semantic snapshot and the post-commit event exactly match the
	/// native engine's documented behaviour (see input.cpp ProcessNormalizedInput/ApplyTextRanges).
	/// </summary>
	[Test]
	public void CompositionLifecycleUpdatesSemanticsAndProducesTextChangeProposed()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip.

		using var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);
		try
		{
			var (viewport, _) = SetUpFocusedTextBox(context);

			// CompositionStart carries no text; CompositionUpdate carries the live, uncommitted composition string.
			context.InjectInputText(NormalizedInput.CompositionStart(time_ms: 1), null);
			context.InjectInputText(NormalizedInput.CompositionUpdate(time_ms: 2), "ab", caret: 2, selectionStart: 0, selectionEnd: 2);

			// While composing, the live text is only ever visible through the semantic snapshot, never through an event.
			context.Update(viewport);
			var mid_composition = Array.Find(context.CaptureSemantics(), n => n.Id == new ControlId(2));
			Assert.NotNull(mid_composition);
			Assert.True((mid_composition!.TextFlags & ESemanticTextFlag.Composing) != 0);
			Assert.Equal(0U, mid_composition.CompositionStart);
			Assert.Equal(2U, mid_composition.CompositionLength);

			// The input view must see current focus and composition without decoding the committed value.
			var composing = context.CaptureSemanticView()[1];
			Assert.Equal(mid_composition.Id, composing.Id);
			Assert.True((composing.State & ESemanticState.Focused) != 0);
			Assert.Equal(mid_composition.TextFlags, composing.TextFlags);

			// Committing does not require a new tree revision.
			context.InjectInputText(NormalizedInput.CompositionCommit(time_ms: 3), "AB");

			// The completed focusing click was drained by the setup helper, so only the committed proposal remains.
			var events = context.DrainEvents();
			Assert.Equal(1, events.Length);
			Assert.Equal(EEventKind.TextChangeProposed, events[0].Kind);
			Assert.Equal(new ControlId(2), events[0].ControlId);
			Assert.Equal("AB", events[0].Payload);

			// The composition is over: a fresh snapshot must show no residual composition state.
			context.Update(viewport);
			var after_commit = Array.Find(context.CaptureSemantics(), n => n.Id == new ControlId(2));
			Assert.NotNull(after_commit);
			Assert.True((after_commit!.TextFlags & ESemanticTextFlag.Composing) == 0);
			Assert.Equal(after_commit.TextFlags, context.CaptureSemanticView()[1].TextFlags);
		}
		finally
		{
			context.Dispose();
		}
	}

	/// <summary>CompositionCancel must discard the pending composition without ever proposing a text change, restoring the pre-composition edit exactly.</summary>
	[Test]
	public void CompositionCancelDiscardsPendingComposition()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip.

		using var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);
		try
		{
			var (viewport, _) = SetUpFocusedTextBox(context);

			context.InjectInputText(NormalizedInput.CompositionStart(time_ms: 1), null);
			context.InjectInputText(NormalizedInput.CompositionUpdate(time_ms: 2), "ab", caret: 2, selectionStart: 0, selectionEnd: 2);
			context.InjectInputText(NormalizedInput.CompositionCancel(time_ms: 3), null);

			// The completed focusing click was drained by the setup helper; cancellation proposes nothing.
			var events = context.DrainEvents();
			Assert.Equal(0, events.Length);

			context.Update(viewport);
			var semantics = Array.Find(context.CaptureSemantics(), n => n.Id == new ControlId(2));
			Assert.NotNull(semantics);
			Assert.True((semantics!.TextFlags & ESemanticTextFlag.Composing) == 0);
		}
		finally
		{
			context.Dispose();
		}
	}

	/// <summary>InjectInputText must reject a text-carrying kind given no text, and a non-text-carrying kind given text, before ever reaching native code.</summary>
	[Test]
	public void InjectInputTextRejectsInconsistentTextCombinations()
	{
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return; // No live D3D12 device is available in this environment; skip.

		using var runtime = new UiRuntime();
		var context = runtime.CreateContext(device: lease);
		try
		{
			// CompositionUpdate has nothing to compose without text.
			Assert.Throws<ArgumentException>(() => context.InjectInputText(NormalizedInput.CompositionUpdate(time_ms: 0), null));

			// CompositionStart never carries a text payload.
			Assert.Throws<ArgumentException>(() => context.InjectInputText(NormalizedInput.CompositionStart(time_ms: 0), "unexpected"));
		}
		finally
		{
			context.Dispose();
		}
	}

	/// <summary>Focus follows transactions immediately, while pointer hits follow only the most recent layout.</summary>
	[Test]
	public void RoutingQueriesRespectFrameBoundaries()
	{
		// Use the live native input state, not a synthetic semantic snapshot.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var (viewport, id) = SetUpFocusedTextBox(context);
		Assert.Equal(id, context.FocusedControl);
		Assert.Equal(id, context.HitTest(0, 0)!.Value.Id);
		Assert.True(context.HitTest(100, 10) == null);
		Assert.True(context.HitTest(10, 30) == null);
		Assert.True(context.HitTest(10, 10, new ControlId[] { new(1) }) == null);

		// Replace the focused text box with overlapping buttons. Only focus changes before the next layout.
		var builder = new UiTransactionBuilder();
		var button = new UiControlDesc { Id = new(3), ParentId = new(1), Type = EControlType.Button, Focusable = true, Layout = new UiLayoutParams { Width = 100, Height = 30, HAlign = EHAlign.Left, VAlign = EVAlign.Top } };
		var next = button with { Id = new(4) };
		var last = button with { Id = new(5) };
		builder.Upsert(button).Upsert(next).Upsert(last).Remove(id).Apply(context, 1, 2);
		Assert.Equal(button.Id, context.FocusedControl);
		Assert.Equal(id, context.HitTest(10, 10)!.Value.Id);
		context.Update(viewport);
		Assert.Equal(last.Id, context.HitTest(10, 10)!.Value.Id);

		// No layout or event drain is needed to recover focus.
		builder.Reset().Upsert(button with { Visibility = EVisibility.Hidden }).Apply(context, 2, 3);
		Assert.Equal(next.Id, context.FocusedControl);
		builder.Reset().Upsert(next with { Enabled = false }).Apply(context, 3, 4);
		Assert.Equal(last.Id, context.FocusedControl);
		builder.Reset().Remove(last.Id).Apply(context, 4, 5);
		Assert.Equal(ControlId.None, context.FocusedControl);
		context.Update(viewport);
		Assert.Equal(next.Id, context.HitTest(10, 10)!.Value.Id);
		Assert.True(context.EventCount() > 0);
	}

	/// <summary>Pointer hits ignore descendants of world roots culled in the last Update, because nothing of them is drawn.</summary>
	[Test]
	public void RoutingHitTestSkipsCulledWorldRoots()
	{
		// Without a camera every world root is culled. A Canvas root's children keep their explicit sizes, so they still report positive bounds and Visible state.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var root = new UiControlDesc { Id = new(1), Type = EControlType.Root, RootPolicy = ERootPolicy.Overlay, LayoutMode = ELayoutMode.Canvas, World = new UiWorldRootParams { Anchor = new Vec3(0, 0, -5) }, Layout = new UiLayoutParams { Width = 100, Height = 100 } };
		var button = new UiControlDesc { Id = new(2), ParentId = root.Id, Type = EControlType.Button, Layout = new UiLayoutParams { Width = 50, Height = 30, CanvasX = 10, CanvasY = 10 } };
		new UiTransactionBuilder().Upsert(root).Upsert(button).Apply(context, 0, 1);
		context.Update(new ViewportState(800, 600, 800, 600, 0, 0, 800, 600, 96f, 0.0));

		// The query must reject a point that lies inside the culled child's reported bounds.
		var semantic = Array.Find(context.CaptureSemantics(), x => x.Id == button.Id)!;
		var b = semantic.Bounds;
		Assert.True((semantic.State & ESemanticState.Visible) != 0 && b.m_w > 0 && b.m_h > 0);
		Assert.True(context.HitTest(b.m_x + b.m_w * 0.5f, b.m_y + b.m_h * 0.5f) == null);
	}

	/// <summary>An open ComboBox popup hits its owner ahead of other controls, outside the closed face, and honours parent exclusions.</summary>
	[Test]
	public void RoutingHitTestIncludesOpenComboBoxPopup()
	{
		// Open the popup below the combo face with a click, as pointer input would.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var root = new UiControlDesc { Id = new(1), Type = EControlType.Root };
		var combo = new UiControlDesc { Id = new(2), ParentId = root.Id, Type = EControlType.ComboBox, Focusable = true, Items = new[] { "Alpha", "Beta", "Gamma", "Delta" }, MaxVisibleItems = 3, Layout = new UiLayoutParams { Width = 160, Height = 28, HAlign = EHAlign.Left, VAlign = EVAlign.Top } };
		new UiTransactionBuilder().Upsert(root).Upsert(combo).Apply(context, 0, 1);
		context.Update(new ViewportState(220, 120, 220, 120, 0, 0, 220, 120, 96, 0));
		Assert.True(context.HitTest(10, 84) == null);
		context.InjectInput(NormalizedInput.PointerButtonDown(10, 10, EPointerButton.Left, EPointerButtonMask.Left, EInputModifier.None, time_ms: 0));
		context.InjectInput(NormalizedInput.PointerButtonUp(10, 10, EPointerButton.Left, EPointerButtonMask.None, EInputModifier.None, time_ms: 0));

		// A popup row outside the face hits the combo and reports the popup's bounds.
		var hit = context.HitTest(10, 84);
		Assert.True(hit != null);
		Assert.Equal(combo.Id, hit!.Value.Id);
		Assert.True(hit.Value.Bounds.m_y >= 28f);
		Assert.True(context.HitTest(10, 84, new ControlId[] { root.Id }) == null);

		// The popup geometry is that of the last Update, even after a transaction shrinks the popup.
		new UiTransactionBuilder().Upsert(combo with { MaxVisibleItems = 1 }).Apply(context, 1, 2);
		Assert.Equal(combo.Id, context.HitTest(10, 84)?.Id ?? ControlId.None);
		context.Update(new ViewportState(220, 120, 220, 120, 0, 0, 220, 120, 96, 0));
		Assert.True(context.HitTest(10, 84) == null);
	}

	/// <summary>An open ComboBox popup is painted last within its owner's pass, so a Screen control above a world Overlay popup wins the hit.</summary>
	[Test]
	public void RoutingHitTestRanksComboBoxPopupWithinItsPass()
	{
		// A full-viewport Screen button overlaps a ComboBox in a world Overlay root, which is centred in the viewport by the camera.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var screen = new UiControlDesc { Id = new(1), Type = EControlType.Root };
		var cover = new UiControlDesc { Id = new(2), ParentId = screen.Id, Type = EControlType.Button };
		var world = new UiControlDesc { Id = new(3), Type = EControlType.Root, RootPolicy = ERootPolicy.Overlay, World = new UiWorldRootParams { Anchor = new Vec3(0, 0, -5), Sizing = EWorldSizing.ConstantDip }, Layout = new UiLayoutParams { Width = 160, Height = 100 } };
		var combo = new UiControlDesc { Id = new(4), ParentId = world.Id, Type = EControlType.ComboBox, Focusable = true, Items = new[] { "Alpha", "Beta", "Gamma" }, MaxVisibleItems = 3, Layout = new UiLayoutParams { Width = 160, Height = 28, HAlign = EHAlign.Left, VAlign = EVAlign.Top } };
		new UiTransactionBuilder().Upsert(screen).Upsert(cover).Upsert(world).Upsert(combo).Apply(context, 0, 1);
		var camera = new CameraState(Vec3.Zero, new Vec3(0, 0, -1), new Vec3(0, 1, 0), EProjection.Perspective, 1.0f, 1.0f, 0.1f, 100f);
		var viewport = new ViewportState(400, 300, 400, 300, 0, 0, 400, 300, 96, 0, camera);
		context.Update(viewport);

		// Open the popup through pointer input, which routes the click to the later root.
		var face = Array.Find(context.CaptureSemantics(), x => x.Id == combo.Id)!.Bounds;
		Assert.True(face.m_w > 0 && face.m_h > 0);
		context.InjectInput(NormalizedInput.PointerButtonDown(face.m_x + 5, face.m_y + 5, EPointerButton.Left, EPointerButtonMask.Left, EInputModifier.None, time_ms: 0));
		context.InjectInput(NormalizedInput.PointerButtonUp(face.m_x + 5, face.m_y + 5, EPointerButton.Left, EPointerButtonMask.None, EInputModifier.None, time_ms: 0));
		context.Update(viewport);

		// The Screen pass paints over the Overlay popup. Without the Screen root, the popup owner is hit.
		var x = face.m_x + 5;
		var y = face.m_y + face.m_h + 5;
		Assert.Equal(cover.Id, context.HitTest(x, y)?.Id ?? ControlId.None);
		Assert.Equal(combo.Id, context.HitTest(x, y, new ControlId[] { screen.Id })?.Id ?? ControlId.None);
	}

	/// <summary>
	/// Apply a one-root-one-TextBox transaction, update the viewport once so layout/hit-testing is current, then press
	/// inside the TextBox's laid-out bounds to focus it. Returns the viewport used, so callers can Update() again later.
	/// </summary>
	private static (ViewportState Viewport, ControlId TextBoxId) SetUpFocusedTextBox(UiContext context)
	{
		var root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root };
		var text_box = new UiControlDesc
		{
			Id = new ControlId(2),
			ParentId = new ControlId(1),
			Type = EControlType.TextBox,
			Focusable = true,
			Layout = new UiLayoutParams { Width = 100, Height = 30, HAlign = EHAlign.Left, VAlign = EVAlign.Top },
		};

		var builder = new UiTransactionBuilder();
		builder.Upsert(root).Upsert(text_box);
		builder.Apply(context, base_revision: 0, revision: 1);

		var viewport = new ViewportState(800, 600, 800, 600, 0, 0, 800, 600, 96f, 0.0);
		context.Update(viewport);

		// A completed click inside the TextBox focuses it and leaves no pointer capture active.
		context.InjectInput(NormalizedInput.PointerButtonDown(10, 10, EPointerButton.Left, EPointerButtonMask.Left, EInputModifier.None, time_ms: 0));
		context.InjectInput(NormalizedInput.PointerButtonUp(10, 10, EPointerButton.Left, EPointerButtonMask.None, EInputModifier.None, time_ms: 0));

		// Keep composition assertions independent of the focus and capture events produced by setup.
		var setup_events = context.DrainEvents();
		Assert.Equal(2, setup_events.Length);
		Assert.Equal(EEventKind.FocusChanged, setup_events[0].Kind);
		Assert.Equal(EEventKind.PointerCaptureChanged, setup_events[1].Kind);
		return (viewport, new ControlId(2));
	}

	/// <summary>Require 'action' to throw a View3dUiException whose Status equals 'expected'.</summary>
	private static void ExpectStatus(EStatus expected, Action action)
	{
		try
		{
			action();
			throw new UnitTestException($"Expected native status {expected}.");
		}
		catch (View3dUiException ex)
		{
			Assert.Equal(expected, ex.Status);
		}
	}
}

/// <summary>
/// Validates the JSON layer (Json.UiDocument): pure-managed parsing must produce field-for-field identical descriptors to
/// the same document built directly through Descriptors.cs, and every malformed/unknown/dangling/duplicate input must be
/// rejected with a bounded, path-qualified UiJsonException before any native call would ever be attempted.
/// </summary>
[TestFixture]
public sealed class TestUiJson
{
	/// <summary>Visibility round-trips as a closed three-state string, and the superseded boolean is rejected.</summary>
	[Test]
	public void VisibilityIsAThreeStateContract()
	{
		foreach (var visibility in new[] { EVisibility.Visible, EVisibility.Hidden, EVisibility.Collapsed })
		{
			var json = $@"{{ ""schema_version"": 3, ""tree"": [ {{ ""id"": 1, ""type"": ""Root"", ""visibility"": ""{visibility}"" }} ] }}";
			var parsed = UiDocument.Parse(json);
			Assert.Equal(visibility, parsed.Controls[0].Visibility);
			Assert.Equal(visibility, UiDocument.Parse(parsed.Serialize()).Controls[0].Visibility);
		}

		// Omission preserves the default; unknown values and old properties cannot silently show a hidden control.
		Assert.Equal(EVisibility.Visible, UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"" } ] }").Controls[0].Visibility);
		ExpectJsonError("$.tree[0].visibility", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""visibility"": ""Bogus"" } ] }"));
		ExpectJsonError("$.tree[0].visibility", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""visibility"": 2 } ] }"));
		ExpectJsonError("$.tree[0].visible", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""visible"": false } ] }"));
	}

	/// <summary>Undeclared style channels draw nothing but keep the control's content (such as text) fully opaque.</summary>
	[Test]
	public void UndeclaredStyleChannelsKeepContentOpaque()
	{
		// A style with no states, and one that declares only its normal state
		var document = UiDocument.Parse("""{"schema_version":3,"styles":[{"id":1},{"id":2,"states":{"normal":{"visual":{"fill":"#3060C0FF"}}}}],"tree":[{"id":1,"type":"Root"}]}""");
		for (var channel = EStateChannel.Normal; channel != EStateChannel.Count; ++channel)
		{
			// Every undeclared channel resolves to the empty visual with full opacity
			Assert.Equal(StyleVisual.Empty, document.Styles[0].GetVisual(channel));
			Assert.Equal(1f, document.Styles[0].GetVisual(channel).m_opacity);
			if (channel != EStateChannel.Normal)
				Assert.Equal(StyleVisual.Empty, document.Styles[1].GetVisual(channel));
		}
	}

	private const string ValidDocument = @"{
		""schema_version"": 3,
		""resources"": [ { ""id"": 1, ""kind"": ""Font"", ""name"": ""Segoe UI"", ""font_size"": 14 } ],
		""styles"": [ {
			""id"": 1,
			""states"": {
				""normal"": { ""visual"": { ""fill"": ""#3060C0FF"" } },
				""hover"": { ""visual"": { ""fill"": ""#4070D0FF"" }, ""transition"": { ""duration_ms"": 120, ""easing"": ""EaseInOut"" } }
			}
		} ],
		""templates"": [ {
			""id"": 1,
			""applies_to"": ""Button"",
			""parts"": [
				{ ""role"": ""Background"", ""style_id"": 1 },
				{ ""role"": ""Text"", ""margin_left"": 4, ""margin_right"": 4 }
			]
		} ],
		""tree"": [ {
			""id"": 1,
			""type"": ""Root"",
			""children"": [ {
				""id"": 2,
				""type"": ""Button"",
				""style_id"": 1,
				""template_id"": 1,
				""font_resource_id"": 1,
				""text"": ""OK"",
				""name"": ""OkButton"",
				""description"": ""Confirms the dialog"",
				""focusable"": true,
				""layout"": { ""width"": 100, ""height"": 30, ""h_align"": ""Center"", ""v_align"": ""Center"" }
			} ]
		} ]
	}";

	/// <summary>A parsed document must produce the exact same descriptors as building the equivalent model directly through Descriptors.cs.</summary>
	[Test]
	public void ParseConvergesWithRuntimeConstruction()
	{
		var document = UiDocument.Parse(ValidDocument);
		Assert.Equal(UiDocument.CurrentSchemaVersion, document.SchemaVersion);
		Assert.Equal(1, document.Resources.Count);
		Assert.Equal(1, document.Styles.Count);
		Assert.Equal(1, document.Templates.Count);
		Assert.Equal(2, document.Controls.Count);

		var expected_resource = new UiResourceDesc { Id = new ResourceId(1), Kind = EResourceKind.Font, Name = "Segoe UI", FontSize = 14 };
		AssertResourcesEqual(expected_resource, document.Resources[0]);

		var expected_style = new UiStyleDesc { Id = new StyleId(1) };
		expected_style.SetVisual(EStateChannel.Normal, new StyleVisual(new Colour(0x30 / 255f, 0x60 / 255f, 0xC0 / 255f, 1f)));
		expected_style.SetVisual(EStateChannel.Hover, new StyleVisual(new Colour(0x40 / 255f, 0x70 / 255f, 0xD0 / 255f, 1f)));
		expected_style.SetTransition(EStateChannel.Hover, new TransitionDesc(120, EEasing.EaseInOut));
		AssertStylesEqual(expected_style, document.Styles[0]);

		var expected_template = new UiTemplateDesc { Id = new TemplateId(1), AppliesTo = EControlType.Button };
		expected_template.AddPart(new UiTemplatePart(ETemplatePart.Background, new StyleId(1)));
		expected_template.AddPart(new UiTemplatePart(ETemplatePart.Text, margin_left: 4, margin_right: 4));
		AssertTemplatesEqual(expected_template, document.Templates[0]);

		var expected_root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root };
		AssertControlsEqual(expected_root, document.Controls[0]);

		var expected_button = new UiControlDesc
		{
			Id = new ControlId(2),
			ParentId = new ControlId(1),
			Type = EControlType.Button,
			StyleId = new StyleId(1),
			TemplateId = new TemplateId(1),
			FontResourceId = new ResourceId(1),
			Text = "OK",
			Name = "OkButton",
			Description = "Confirms the dialog",
			Focusable = true,
			Layout = new UiLayoutParams { Width = 100, Height = 30, HAlign = EHAlign.Center, VAlign = EVAlign.Center },
		};
		AssertControlsEqual(expected_button, document.Controls[1]);

		// Every descriptor Parse() produced must also build a transaction builder that packs without error.
		var builder = document.ToTransactionBuilder();
		Assert.NotNull(builder);
	}

	/// <summary>Serialize() called twice on the same parsed instance must produce byte-identical text; canonical serialization has no hidden non-determinism (e.g. dictionary/hash-set ordering).</summary>
	[Test]
	public void SerializeIsDeterministicAcrossCalls()
	{
		var document = UiDocument.Parse(ValidDocument);
		Assert.Equal(document.Serialize(), document.Serialize());
	}

	/// <summary>Serializing already-canonical text, reparsing it, and serializing again must reproduce the exact same text unchanged (Serialize() is idempotent under round-trip).</summary>
	[Test]
	public void SerializeIsIdempotent()
	{
		var canonical = UiDocument.Parse(ValidDocument).Serialize();
		var reparsed = UiDocument.Parse(canonical).Serialize();
		Assert.Equal(canonical, reparsed);
	}

	/// <summary>
	/// Two source documents that are semantically equivalent but differently shaped - reordered top-level properties,
	/// mixed-case hex colours, and a 6-digit colour equivalent to an explicit 8-digit-with-FF-alpha colour - must
	/// canonicalize to byte-identical serialized text, proving Serialize() output can be compared as plain strings to
	/// test document equivalence.
	/// </summary>
	[Test]
	public void SerializeCanonicalizesEquivalentInputs()
	{
		const string variant_a = @"{
			""schema_version"": 3,
			""resources"": [ { ""id"": 1, ""kind"": ""Colour"", ""colour"": ""#3060C0"" } ],
			""styles"": [],
			""templates"": [],
			""tree"": [ { ""id"": 1, ""type"": ""Root"" } ]
		}";
		const string variant_b = @"{
			""tree"": [ { ""type"": ""Root"", ""id"": 1 } ],
			""templates"": [],
			""styles"": [],
			""resources"": [ { ""colour"": ""#3060c0ff"", ""kind"": ""Colour"", ""id"": 1 } ],
			""schema_version"": 3
		}";

		var canonical_a = UiDocument.Parse(variant_a).Serialize();
		var canonical_b = UiDocument.Parse(variant_b).Serialize();
		Assert.Equal(canonical_a, canonical_b);
	}

	/// <summary>Malformed JSON text must be rejected before any tree-walking begins.</summary>
	[Test]
	public void MalformedJsonIsRejected()
	{
		Assert.Throws<UiJsonException>(() => UiDocument.Parse("{ not valid json"));
	}

	/// <summary>A non-object document root is rejected at the document root path.</summary>
	[Test]
	public void NonObjectRootIsRejected()
	{
		ExpectJsonError("$", () => UiDocument.Parse("[1, 2, 3]"));
	}

	/// <summary>An unsupported schema_version is rejected before any resource/style/template/control content is parsed.</summary>
	[Test]
	public void UnsupportedSchemaVersionIsRejected()
	{
		ExpectJsonError("$.schema_version", () => UiDocument.Parse(@"{ ""schema_version"": 1 }"));
		ExpectJsonError("$.schema_version", () => UiDocument.Parse(@"{ ""schema_version"": 2 }"));
		ExpectJsonError("$.schema_version", () => UiDocument.Parse(@"{ ""schema_version"": 4 }"));
	}

	/// <summary>An unrecognised closed-vocabulary enum string is rejected with the offending property's path.</summary>
	[Test]
	public void UnknownControlTypeIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Bogus"" } ] }";
		ExpectJsonError("$.tree[0].type", () => UiDocument.Parse(json));
	}

	/// <summary>A control referencing a style id not declared in the document's "styles" array is rejected.</summary>
	[Test]
	public void DanglingStyleReferenceIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""style_id"": 99 } ] }";
		ExpectJsonError("$.tree[0].style_id", () => UiDocument.Parse(json));
	}

	/// <summary>A control referencing a template id not declared in the document's "templates" array is rejected.</summary>
	[Test]
	public void DanglingTemplateReferenceIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""template_id"": 42 } ] }";
		ExpectJsonError("$.tree[0].template_id", () => UiDocument.Parse(json));
	}

	/// <summary>A control referencing a font resource id not declared in the document's "resources" array is rejected.</summary>
	[Test]
	public void DanglingFontResourceReferenceIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""font_resource_id"": 7 } ] }";
		ExpectJsonError("$.tree[0].font_resource_id", () => UiDocument.Parse(json));
	}

	/// <summary>A control id of 0 (ControlId.None) is never a valid control identity.</summary>
	[Test]
	public void ZeroControlIdIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""tree"": [ { ""id"": 0, ""type"": ""Root"" } ] }";
		ExpectJsonError("$.tree[0].id", () => UiDocument.Parse(json));
	}

	/// <summary>Two controls declaring the same id anywhere in the tree are rejected as a duplicate identity.</summary>
	[Test]
	public void DuplicateControlIdIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""tree"": [
			{ ""id"": 1, ""type"": ""Root"", ""children"": [ { ""id"": 2, ""type"": ""Panel"" } ] },
			{ ""id"": 2, ""type"": ""Root"" }
		] }";
		ExpectJsonError("$.tree[1].id", () => UiDocument.Parse(json));
	}

	/// <summary>Two resources declaring the same id are rejected as a duplicate identity.</summary>
	[Test]
	public void DuplicateResourceIdIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""resources"": [
			{ ""id"": 1, ""kind"": ""Font"" },
			{ ""id"": 1, ""kind"": ""Colour"" }
		] }";
		ExpectJsonError("$.resources[1].id", () => UiDocument.Parse(json));
	}

	/// <summary>A template may not declare more than UiTemplateDesc.MaxParts parts.</summary>
	[Test]
	public void TemplatePartOverflowIsRejected()
	{
		var parts = new StringBuilder();
		for (var i = 0; i != UiTemplateDesc.MaxParts + 1; ++i)
		{
			if (i != 0)
				parts.Append(',');
			parts.Append(@"{ ""role"": ""Ticks"" }");
		}
		var json = $@"{{ ""schema_version"": 3, ""templates"": [ {{ ""id"": 1, ""applies_to"": ""Button"", ""parts"": [ {parts} ] }} ] }}";
		ExpectJsonError($"$.templates[0].parts[{UiTemplateDesc.MaxParts}]", () => UiDocument.Parse(json));
	}

	/// <summary>A colour string that is not exactly "#RRGGBB" or "#RRGGBBAA" is rejected.</summary>
	[Test]
	public void MalformedColourHexIsRejected()
	{
		var json = @"{ ""schema_version"": 3, ""resources"": [ { ""id"": 1, ""kind"": ""Colour"", ""colour"": ""#12345"" } ] }";
		ExpectJsonError("$.resources[0].colour", () => UiDocument.Parse(json));
	}

	private const string ImageSkinDocument = @"{
		""schema_version"": 3,
		""resources"": [
			{ ""id"": 1, ""kind"": ""Image"", ""texture"": ""hud_atlas"" },
			{ ""id"": 2, ""kind"": ""Font"", ""name"": ""Segoe UI"", ""font_size"": 11 }
		],
		""styles"": [ {
			""id"": 1,
			""states"": { ""normal"": { ""visual"": { ""image"": {
				""image_id"": 1, ""source"": { ""x"": 0, ""y"": 0, ""w"": 32, ""h"": 32 },
				""slice_left"": 8, ""slice_top"": 8, ""slice_right"": 8, ""slice_bottom"": 8, ""slice_scale"": 0.5
			} } } }
		} ],
		""templates"": [ {
			""id"": 1,
			""applies_to"": ""Slider"",
			""parts"": [
				{ ""role"": ""Track"", ""style_id"": 1, ""width"": 6 },
				{ ""role"": ""Thumb"", ""style_id"": 1, ""width"": 20, ""height"": 12 },
				{ ""role"": ""Ticks"", ""ticks"": { ""interval"": 0.25, ""major_every"": 2, ""major_length"": 8, ""minor_length"": 4, ""thickness"": 1, ""align"": ""Max"", ""label_font_id"": 2, ""label_decimals"": 1, ""label_gap"": 3 } }
			]
		} ],
		""tree"": [ { ""id"": 1, ""type"": ""Root"", ""children"": [
			{ ""id"": 2, ""type"": ""Slider"", ""style_id"": 1, ""template_id"": 1, ""orientation"": ""Vertical"", ""value"": 0.5, ""layout"": { ""width"": 40, ""height"": 200 } }
		] } ]
	}";

	/// <summary>A v3 document with an image resource, image-brush style, and vertical slider template parses to the expected descriptors and round-trips canonically.</summary>
	[Test]
	public void ImageSkinDocumentParsesAndRoundTrips()
	{
		// The image resource keeps its texture key; its handle is resolved later
		var document = UiDocument.Parse(ImageSkinDocument);
		Assert.Equal(EResourceKind.Image, document.Resources[0].Kind);
		Assert.Equal(IntPtr.Zero, document.Resources[0].Texture);
		Assert.Equal("hud_atlas", document.TextureKeys[new ResourceId(1)]);
		Assert.Equal(1, document.TextureKeys.Count);

		// The style image brush defaults its tint to white
		var expected_brush = new ImageBrush(new ResourceId(1), new Rect(0, 0, 32, 32), 8, 8, 8, 8, 0.5f);
		Assert.Equal(expected_brush, document.Styles[0].GetVisual(EStateChannel.Normal).m_image);
		Assert.Equal(ImageBrush.None, document.Styles[0].GetVisual(EStateChannel.Hover).m_image);

		// The template keeps its ordered role parts and tick settings
		var expected_template = new UiTemplateDesc { Id = new TemplateId(1), AppliesTo = EControlType.Slider };
		expected_template.AddPart(new UiTemplatePart(ETemplatePart.Track, new StyleId(1), width: 6));
		expected_template.AddPart(new UiTemplatePart(ETemplatePart.Thumb, new StyleId(1), width: 20, height: 12));
		expected_template.AddPart(new UiTemplatePart(ETemplatePart.Ticks, ticks: new TickParams(0.25f, 2, 8, 4, 1, EAnchorPoint.Max, new ResourceId(2), 1, 3)));
		AssertTemplatesEqual(expected_template, document.Templates[0]);
		Assert.Equal(EOrientation.Vertical, document.Controls[1].Orientation);
		Assert.Equal(EOrientation.Horizontal, document.Controls[0].Orientation);

		// Canonical text is stable under a parse round trip
		var canonical = document.Serialize();
		Assert.Equal(canonical, UiDocument.Parse(canonical).Serialize());
	}

	/// <summary>Building a transaction from a document with Image resources needs a lookup that resolves every texture key.</summary>
	[Test]
	public void ImageResourceNeedsTextureLookup()
	{
		var document = UiDocument.Parse(ImageSkinDocument);
		ExpectJsonError("$.resources[0].texture", () => document.ToTransactionBuilder());
		ExpectJsonError("$.resources[0].texture", () => document.ToTransactionBuilder(key => null));
	}

	/// <summary>Image resources must name a texture key, other kinds must not, and image and tick references must name resources of the right kind.</summary>
	[Test]
	public void ImageSkinReferencesAreValidated()
	{
		// Texture keys belong only to Image resources
		ExpectJsonError("$.resources[0].texture", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""resources"": [ { ""id"": 1, ""kind"": ""Image"" } ] }"));
		ExpectJsonError("$.resources[0].texture", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""resources"": [ { ""id"": 1, ""kind"": ""Font"", ""texture"": ""x"" } ] }"));

		// An image brush must name an Image resource
		ExpectJsonError("$.styles[0].states.normal.visual.image.image_id", () => UiDocument.Parse(@"{ ""schema_version"": 3,
			""resources"": [ { ""id"": 1, ""kind"": ""Font"" } ],
			""styles"": [ { ""id"": 1, ""states"": { ""normal"": { ""visual"": { ""image"": { ""image_id"": 1 } } } } } ] }"));

		// Part styles must exist and tick labels must use a Font resource
		ExpectJsonError("$.templates[0].parts[0].style_id", () => UiDocument.Parse(@"{ ""schema_version"": 3,
			""templates"": [ { ""id"": 1, ""applies_to"": ""Slider"", ""parts"": [ { ""role"": ""Track"", ""style_id"": 9 } ] } ] }"));
		ExpectJsonError("$.templates[0].parts[0].ticks.label_font_id", () => UiDocument.Parse(@"{ ""schema_version"": 3,
			""resources"": [ { ""id"": 1, ""kind"": ""Colour"" } ],
			""templates"": [ { ""id"": 1, ""applies_to"": ""Slider"", ""parts"": [ { ""role"": ""Ticks"", ""ticks"": { ""label_font_id"": 1 } } ] } ] }"));

		// Unknown roles and orientations are rejected
		ExpectJsonError("$.templates[0].parts[0].role", () => UiDocument.Parse(@"{ ""schema_version"": 3,
			""templates"": [ { ""id"": 1, ""applies_to"": ""Slider"", ""parts"": [ { ""role"": ""PART_Track"" } ] } ] }"));
		ExpectJsonError("$.tree[0].orientation", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""orientation"": ""Diagonal"" } ] }"));
	}

	/// <summary>Text alignment defaults to Left, reaches the wire descriptor, and is read, written, and validated by the JSON document.</summary>
	[Test]
	public void TextAlignPacksParsesAndRoundTrips()
	{
		// The authored alignment is packed into the native descriptor
		var control = new UiControlDesc { Id = new ControlId(2), Type = EControlType.Text, TextAlign = ETextAlign.Center };
		var builder = new UiTransactionBuilder().Upsert(control);
		Assert.Equal(ETextAlign.Center, builder.DebugControls[0].m_text_align);

		// JSON reads the alignment, defaults it to Left, and keeps it through a canonical round trip
		var document = UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""children"": [
			{ ""id"": 2, ""type"": ""Text"", ""text"": ""A"", ""text_align"": ""Right"" } ] } ] }");
		Assert.Equal(ETextAlign.Left, document.Controls[0].TextAlign);
		Assert.Equal(ETextAlign.Right, document.Controls[1].TextAlign);
		var canonical = document.Serialize();
		Assert.Equal(ETextAlign.Right, UiDocument.Parse(canonical).Controls[1].TextAlign);
		Assert.Equal(canonical, UiDocument.Parse(canonical).Serialize());

		// Unknown alignments are rejected
		ExpectJsonError("$.tree[0].text_align", () => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""text_align"": ""Justify"" } ] }"));
	}

	/// <summary>Compare two resource descriptors field-by-field for a more precise failure message than the record's own value equality gives.</summary>
	private static void AssertResourcesEqual(UiResourceDesc expected, UiResourceDesc actual)
	{
		Assert.Equal(expected.Id, actual.Id);
		Assert.Equal(expected.Kind, actual.Kind);
		Assert.Equal(expected.Colour, actual.Colour);
		Assert.Equal(expected.Name, actual.Name);
		Assert.Equal(expected.FontSize, actual.FontSize);
		Assert.Equal(expected.Texture, actual.Texture);
		Assert.Equal(expected.ImageWidth, actual.ImageWidth);
		Assert.Equal(expected.ImageHeight, actual.ImageHeight);
	}

	/// <summary>Compare two style descriptors field-by-field, across every EStateChannel.</summary>
	private static void AssertStylesEqual(UiStyleDesc expected, UiStyleDesc actual)
	{
		Assert.Equal(expected.Id, actual.Id);
		for (var channel = 0; channel != (int)EStateChannel.Count; ++channel)
		{
			Assert.Equal(expected.GetVisual((EStateChannel)channel), actual.GetVisual((EStateChannel)channel));
			Assert.Equal(expected.GetTransition((EStateChannel)channel), actual.GetTransition((EStateChannel)channel));
		}
	}

	/// <summary>Compare two template descriptors field-by-field, including their ordered parts.</summary>
	private static void AssertTemplatesEqual(UiTemplateDesc expected, UiTemplateDesc actual)
	{
		Assert.Equal(expected.Id, actual.Id);
		Assert.Equal(expected.AppliesTo, actual.AppliesTo);
		Assert.Equal(expected.Parts.Count, actual.Parts.Count);
		for (var i = 0; i != expected.Parts.Count; ++i)
			Assert.Equal(expected.Parts[i], actual.Parts[i]);
	}

	/// <summary>Compare two control descriptors field-by-field for a more precise failure message than the record's own value equality gives.</summary>
	private static void AssertControlsEqual(UiControlDesc expected, UiControlDesc actual)
	{
		Assert.Equal(expected.Id, actual.Id);
		Assert.Equal(expected.ParentId, actual.ParentId);
		Assert.Equal(expected.Type, actual.Type);
		Assert.Equal(expected.RootPolicy, actual.RootPolicy);
		Assert.Equal(expected.LayoutMode, actual.LayoutMode);
		Assert.Equal(expected.TemplateId, actual.TemplateId);
		Assert.Equal(expected.StyleId, actual.StyleId);
		Assert.Equal(expected.Enabled, actual.Enabled);
		Assert.Equal(expected.Visibility, actual.Visibility);
		Assert.Equal(expected.Focusable, actual.Focusable);
		Assert.Equal(expected.ValidationState, actual.ValidationState);
		Assert.Equal(expected.Text, actual.Text);
		Assert.Equal(expected.Name, actual.Name);
		Assert.Equal(expected.Description, actual.Description);
		Assert.Equal(expected.MaxTextLength, actual.MaxTextLength);
		Assert.Equal(expected.FontResourceId, actual.FontResourceId);
		Assert.Equal(expected.Selected, actual.Selected);
		Assert.Equal(expected.ValueSequence, actual.ValueSequence);
		Assert.Equal(expected.Value, actual.Value);
		Assert.Equal(expected.IsIndeterminate, actual.IsIndeterminate);
		Assert.Equal(expected.Minimum, actual.Minimum);
		Assert.Equal(expected.Maximum, actual.Maximum);
		Assert.Equal(expected.Step, actual.Step);
		Assert.Equal(expected.Masked, actual.Masked);
		Assert.Equal(expected.Items, actual.Items);
		Assert.Equal(expected.SelectedIndex, actual.SelectedIndex);
		Assert.Equal(expected.MaxVisibleItems, actual.MaxVisibleItems);
		Assert.Equal(expected.Orientation, actual.Orientation);
		Assert.Equal(expected.TextAlign, actual.TextAlign);
		Assert.Equal(expected.Tooltip, actual.Tooltip);
		Assert.Equal(expected.TooltipStyleId, actual.TooltipStyleId);
		Assert.Equal(expected.TooltipFontResourceId, actual.TooltipFontResourceId);
		Assert.Equal(expected.Layout.Width, actual.Layout.Width);
		Assert.Equal(expected.Layout.Height, actual.Layout.Height);
		Assert.Equal(expected.Layout.HAlign, actual.Layout.HAlign);
		Assert.Equal(expected.Layout.VAlign, actual.Layout.VAlign);
	}

	/// <summary>Require 'action' to throw a UiJsonException whose Path contains 'path_contains'.</summary>
	private static void ExpectJsonError(string path_contains, Action action)
	{
		try
		{
			action();
			throw new UnitTestException($"Expected a UiJsonException whose Path contains \"{path_contains}\".");
		}
		catch (UiJsonException ex)
		{
			Assert.True(ex.Path.Contains(path_contains));
		}
	}
}

/// <summary>Tooltip descriptors, wire packing, declarative round trips, and the native application tooltip entry point.</summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // Uses the single-threaded View3d singleton via UiTestDevice
public sealed class TestUiTooltips
{
	/// <summary>Tooltip text packs into the shared blob, and the root tooltip style and font pack as ids.</summary>
	[Test]
	public void TooltipFieldsPack()
	{
		// Pack a root with tooltip settings and a button with its own tooltip.
		var root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root, TooltipStyleId = new StyleId(5), TooltipFontResourceId = new ResourceId(6) };
		var button = new UiControlDesc { Id = new ControlId(2), ParentId = root.Id, Type = EControlType.Button, Text = "OK", Tooltip = "Confirm\nthe dialog" };
		var builder = new UiTransactionBuilder().Upsert(root).Upsert(button);

		var packed_root = builder.DebugControls[0];
		Assert.Equal(new StyleId(5), packed_root.m_tooltip_style_id);
		Assert.Equal(new ResourceId(6), packed_root.m_tooltip_font_resource_id);
		Assert.Equal(0U, packed_root.m_tooltip_length);

		var packed_button = builder.DebugControls[1];
		Assert.Equal("Confirm\nthe dialog", builder.DebugDecodeBlobText(packed_button.m_tooltip_offset, packed_button.m_tooltip_length));
	}

	/// <summary>Tooltip fields round-trip through JSON, and tooltip style and font references must be declared in the document.</summary>
	[Test]
	public void TooltipJsonRoundTripsAndRejectsDanglingReferences()
	{
		// Round-trip a document that uses every tooltip field.
		const string json = @"{ ""schema_version"": 3,
			""resources"": [ { ""id"": 4, ""kind"": ""Font"", ""name"": ""Segoe UI"", ""font_size"": 12 } ],
			""styles"": [ { ""id"": 3, ""states"": { ""normal"": { ""visual"": { ""fill"": ""#202020FF"" } } } } ],
			""tree"": [ { ""id"": 1, ""type"": ""Root"", ""tooltip_style_id"": 3, ""tooltip_font_resource_id"": 4, ""children"": [
				{ ""id"": 2, ""type"": ""Button"", ""text"": ""OK"", ""tooltip"": ""Confirm"" } ] } ] }";
		var document = UiDocument.Parse(json);
		Assert.Equal(new StyleId(3), document.Controls[0].TooltipStyleId);
		Assert.Equal(new ResourceId(4), document.Controls[0].TooltipFontResourceId);
		Assert.Equal("Confirm", document.Controls[1].Tooltip);
		Assert.Equal(document.Serialize(), UiDocument.Parse(document.Serialize()).Serialize());

		// References to undeclared styles or resources are rejected at the authoring boundary.
		Assert.Throws<UiJsonException>(() => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""tooltip_style_id"": 9 } ] }"));
		Assert.Throws<UiJsonException>(() => UiDocument.Parse(@"{ ""schema_version"": 3, ""tree"": [ { ""id"": 1, ""type"": ""Root"", ""tooltip_font_resource_id"": 9 } ] }"));
	}

	/// <summary>A live context accepts application tooltips for a root, clears them with key zero, and rejects ids that are not roots.</summary>
	[Test]
	public void NativeSetTooltip()
	{
		// Skip only when the environment cannot create the native D3D12-backed context.
		var lease = UiTestDevice.Lease;
		if (lease == null)
			return;

		using var runtime = new UiRuntime();
		using var context = runtime.CreateContext(device: lease);
		var root = new UiControlDesc { Id = new ControlId(1), Type = EControlType.Root };
		var panel = new UiControlDesc { Id = new ControlId(2), ParentId = root.Id, Type = EControlType.Panel };
		new UiTransactionBuilder().Upsert(root).Upsert(panel).Apply(context, 0, 1);

		// Valid calls set and clear the application tooltip.
		context.SetTooltip(root.Id, 7, "Oak tree\nHealth 41/64");
		context.SetTooltip(root.Id, 0, string.Empty);

		// A non-root control is rejected.
		Assert.Throws<View3dUiException>(() => context.SetTooltip(panel.Id, 7, "Panel"));
	}
}
#endif
