using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;

namespace Rylogic.Gfx.UI;

/// <summary>
/// Accumulates one delta transaction's operations, control/resource/style/template upserts, removals, and shared UTF-8 text
/// blob, then applies them all to a UiContext in exactly one native TransactionApply call (implementation-plan.md section
/// 5.3). Every Add*/Upsert/Remove* method appends. Reset before starting a different transaction, not before retrying.
/// Use one builder per outstanding transaction. Do not modify it during Apply, including from reentrant callbacks.
/// </summary>
public sealed unsafe class UiTransactionBuilder
{
	private readonly List<Native.Operation> m_operations = new();
	private readonly List<Native.ControlDesc> m_controls = new();
	private readonly List<Native.ChildOrder> m_child_orders = new();
	private readonly List<ControlId> m_child_ids = new();
	private readonly List<Native.ResourceDesc> m_resources = new();
	private readonly List<Native.StyleDesc> m_styles = new();
	private readonly List<Native.TemplateDesc> m_templates = new();
	private readonly List<Native.ComboBoxItem> m_combo_box_items = new();
	private readonly List<ResourceId> m_resource_removals = new();
	private readonly List<StyleId> m_style_removals = new();
	private readonly List<TemplateId> m_template_removals = new();
	private byte[] m_blob = Array.Empty<byte>();
	private int m_blob_length;

	/// <summary>Discard all queued data, retaining capacity for another transaction. Return this builder.</summary>
	public UiTransactionBuilder Reset()
	{
		// Offsets in the descriptors refer to the other lists and blob, so restart them all together.
		m_operations.Clear();
		m_controls.Clear();
		m_child_orders.Clear();
		m_child_ids.Clear();
		m_resources.Clear();
		m_styles.Clear();
		m_templates.Clear();
		m_combo_box_items.Clear();
		m_resource_removals.Clear();
		m_style_removals.Clear();
		m_template_removals.Clear();
		m_blob_length = 0;
		return this;
	}

	/// <summary>Append 'text' to the shared blob, returning its (offset, length) for a *_offset/*_length pair.</summary>
	public (uint Offset, uint Length) AddText(string text)
	{
		// Empty fields still refer to the current byte position.
		var offset = m_blob_length;
		var length = Native.EncodeUtf8(text.AsSpan(), ref m_blob, offset);
		m_blob_length += length;
		return ((uint)offset, (uint)length);
	}

	/// <summary>Queue an Upsert of 'control' (create-or-update semantics), packing its Text/Name/Description into the shared blob.</summary>
	public UiTransactionBuilder Upsert(UiControlDesc control)
	{
		if (control == null)
			throw new ArgumentNullException(nameof(control));

		// Reject unknown visibility before packing any descriptor or text into the transaction.
		switch (control.Visibility)
		{
			case EVisibility.Visible:
			case EVisibility.Hidden:
			case EVisibility.Collapsed: { break; }
			default: { throw new ArgumentOutOfRangeException(nameof(control.Visibility)); }
		}
		m_controls.Add(ToNative(control));
		m_operations.Add(new Native.Operation
		{
			m_header = NativeHeader.Create<Native.Operation>(),
			m_kind = EOperationKind.Upsert,
			m_target_id = control.Id,
			m_child_order_index = 0,
			m_reserved0 = 0,
		});
		return this;
	}

	/// <summary>Queue a Remove of 'id' and its entire subtree.</summary>
	public UiTransactionBuilder Remove(ControlId id)
	{
		m_operations.Add(new Native.Operation
		{
			m_header = NativeHeader.Create<Native.Operation>(),
			m_kind = EOperationKind.Remove,
			m_target_id = id,
			m_child_order_index = 0,
			m_reserved0 = 0,
		});
		return this;
	}

	/// <summary>Queue a ReplaceSubtree of 'id'; an Upsert recreating 'id' must follow this operation in the same transaction.</summary>
	public UiTransactionBuilder ReplaceSubtree(ControlId id)
	{
		m_operations.Add(new Native.Operation
		{
			m_header = NativeHeader.Create<Native.Operation>(),
			m_kind = EOperationKind.ReplaceSubtree,
			m_target_id = id,
			m_child_order_index = 0,
			m_reserved0 = 0,
		});
		return this;
	}

	/// <summary>Queue a Reorder of 'parent_id''s children to exactly 'children' (must be a permutation of the parent's current children once the transaction is staged).</summary>
	public UiTransactionBuilder Reorder(ControlId parent_id, IReadOnlyList<ControlId> children)
	{
		if (children == null)
			throw new ArgumentNullException(nameof(children));

		var offset = checked((uint)m_child_ids.Count);
		for (var i = 0; i != children.Count; ++i)
			m_child_ids.Add(children[i]);

		var index = checked((uint)m_child_orders.Count);
		m_child_orders.Add(new Native.ChildOrder
		{
			m_parent_id = parent_id,
			m_offset = offset,
			m_count = checked((uint)children.Count),
		});
		m_operations.Add(new Native.Operation
		{
			m_header = NativeHeader.Create<Native.Operation>(),
			m_kind = EOperationKind.Reorder,
			m_target_id = parent_id,
			m_child_order_index = index,
			m_reserved0 = 0,
		});
		return this;
	}

	/// <summary>Append a resource descriptor (upsert-by-id semantics: an id already present in the accepted tree is updated, not duplicated), packing its Name into the shared blob.</summary>
	public UiTransactionBuilder AddResource(UiResourceDesc resource)
	{
		if (resource == null)
			throw new ArgumentNullException(nameof(resource));

		var (name_offset, name_length) = AddText(resource.Name);
		m_resources.Add(new Native.ResourceDesc
		{
			m_header = NativeHeader.Create<Native.ResourceDesc>(),
			m_id = resource.Id,
			m_kind = resource.Kind,
			m_colour = resource.Colour,
			m_name_offset = name_offset,
			m_name_length = name_length,
			m_font_size = resource.FontSize,
			m_texture = unchecked((ulong)resource.Texture.ToInt64()),
			m_image_width = resource.ImageWidth,
			m_image_height = resource.ImageHeight,
		});
		return this;
	}

	/// <summary>Append a style descriptor (upsert-by-id semantics).</summary>
	public UiTransactionBuilder AddStyle(UiStyleDesc style)
	{
		if (style == null)
			throw new ArgumentNullException(nameof(style));

		var native = new Native.StyleDesc
		{
			m_header = NativeHeader.Create<Native.StyleDesc>(),
			m_id = style.Id,
		};
		for (var channel = 0; channel != (int)EStateChannel.Count; ++channel)
		{
			native.SetVisual(channel, style.GetVisual((EStateChannel)channel));
			native.SetTransition(channel, style.GetTransition((EStateChannel)channel));
		}
		m_styles.Add(native);
		return this;
	}

	/// <summary>Append a template descriptor (upsert-by-id semantics).</summary>
	public UiTransactionBuilder AddTemplate(UiTemplateDesc template)
	{
		if (template == null)
			throw new ArgumentNullException(nameof(template));

		var native = new Native.TemplateDesc
		{
			m_header = NativeHeader.Create<Native.TemplateDesc>(),
			m_id = template.Id,
			m_applies_to = template.AppliesTo,
			m_part_count = checked((uint)template.Parts.Count),
		};
		for (var i = 0; i != template.Parts.Count; ++i)
		{
			var part = template.Parts[i];
			native.SetPart(i, new Native.TemplatePart
			{
				m_role = part.Role,
				m_style_id = part.StyleId,
				m_margin_left = part.MarginLeft,
				m_margin_top = part.MarginTop,
				m_margin_right = part.MarginRight,
				m_margin_bottom = part.MarginBottom,
				m_width = part.Width,
				m_height = part.Height,
				m_ticks = part.Ticks,
			});
		}
		m_templates.Add(native);
		return this;
	}

	/// <summary>Queue removal of a previously-accepted resource id. Rejected atomically if the id does not exist or is still referenced by a control present once this transaction's operations have applied.</summary>
	public UiTransactionBuilder RemoveResource(ResourceId id)
	{
		m_resource_removals.Add(id);
		return this;
	}

	/// <summary>Queue removal of a previously-accepted style id. Rejected atomically if the id does not exist or is still referenced by a control present once this transaction's operations have applied.</summary>
	public UiTransactionBuilder RemoveStyle(StyleId id)
	{
		m_style_removals.Add(id);
		return this;
	}

	/// <summary>Queue removal of a previously-accepted template id. Rejected atomically if the id does not exist or is still referenced by a control present once this transaction's operations have applied.</summary>
	public UiTransactionBuilder RemoveTemplate(TemplateId id)
	{
		m_template_removals.Add(id);
		return this;
	}

	/// <summary>
	/// Present every accumulated operation/descriptor/removal and the shared blob as one Transaction, pin them for the
	/// duration of a single native call, and apply them to 'context'. Safe to call more than once on the same builder (for
	/// example to retry after a StaleRevision failure with an updated 'revision'); each call re-pins the same accumulated content.
	/// </summary>
	public void Apply(UiContext context, ulong base_revision, ulong revision)
	{
		// Only the native context owns the accepted tree.
		if (context == null)
			throw new ArgumentNullException(nameof(context));

		// TreeModel.Apply consumes the source ranges synchronously. Never expose retained capacity as queued entries.
		var operations = Entries(m_operations);
		var controls = Entries(m_controls);
		var child_orders = Entries(m_child_orders);
		var child_ids = Entries(m_child_ids);
		var resources = Entries(m_resources);
		var styles = Entries(m_styles);
		var templates = Entries(m_templates);
		var combo_box_items = Entries(m_combo_box_items);
		var resource_removals = Entries(m_resource_removals);
		var style_removals = Entries(m_style_removals);
		var template_removals = Entries(m_template_removals);
		var blob = m_blob.AsSpan(0, m_blob_length);

		// Keep all ranges stationary until the single native call returns.
		fixed (Native.Operation* operations_ptr = operations)
		fixed (Native.ControlDesc* controls_ptr = controls)
		fixed (Native.ChildOrder* child_orders_ptr = child_orders)
		fixed (ControlId* child_ids_ptr = child_ids)
		fixed (Native.ResourceDesc* resources_ptr = resources)
		fixed (Native.StyleDesc* styles_ptr = styles)
		fixed (Native.TemplateDesc* templates_ptr = templates)
		fixed (Native.ComboBoxItem* combo_box_items_ptr = combo_box_items)
		fixed (ResourceId* resource_removals_ptr = resource_removals)
		fixed (StyleId* style_removals_ptr = style_removals)
		fixed (TemplateId* template_removals_ptr = template_removals)
		fixed (byte* blob_ptr = blob)
		{
			// The native ABI counts entries, except for the UTF-8 blob, which counts bytes.
			var transaction = new Native.Transaction
			{
				m_header = NativeHeader.Create<Native.Transaction>(),
				m_base_revision = base_revision,
				m_revision = revision,
				m_operations = (IntPtr)operations_ptr,
				m_operation_count = checked((uint)operations.Length),
				m_controls = (IntPtr)controls_ptr,
				m_control_count = checked((uint)controls.Length),
				m_child_orders = (IntPtr)child_orders_ptr,
				m_child_order_count = checked((uint)child_orders.Length),
				m_child_ids = (IntPtr)child_ids_ptr,
				m_child_id_count = checked((uint)child_ids.Length),
				m_resources = (IntPtr)resources_ptr,
				m_resource_count = checked((uint)resources.Length),
				m_styles = (IntPtr)styles_ptr,
				m_style_count = checked((uint)styles.Length),
				m_templates = (IntPtr)templates_ptr,
				m_template_count = checked((uint)templates.Length),
				m_combo_box_items = (IntPtr)combo_box_items_ptr,
				m_combo_box_item_count = checked((uint)combo_box_items.Length),
				m_resource_removals = (IntPtr)resource_removals_ptr,
				m_resource_removal_count = checked((uint)resource_removals.Length),
				m_style_removals = (IntPtr)style_removals_ptr,
				m_style_removal_count = checked((uint)style_removals.Length),
				m_template_removals = (IntPtr)template_removals_ptr,
				m_template_removal_count = checked((uint)template_removals.Length),
				m_blob = (IntPtr)blob_ptr,
				m_blob_length = checked((uint)blob.Length),
			};
			context.ApplyTransactionCore(&transaction);
		}

		// Return the populated range for a synchronous submission.
		static ReadOnlySpan<T> Entries<T>(List<T> list)
		{
			// .NET Framework has no supported way to borrow a List's backing array.
#if NET5_0_OR_GREATER
			return CollectionsMarshal.AsSpan(list);
#else
			return list.ToArray();
#endif
		}
	}

	/// <summary>
	/// The already-snapshotted native control descriptors queued so far, exposed only so unit tests can prove that mutating a
	/// UiControlDesc after Upsert cannot change what was queued; production code should never need this.
	/// </summary>
	internal IReadOnlyList<Native.ControlDesc> DebugControls
	{
		get
		{
			return m_controls;
		}
	}

	/// <summary>
	/// The already-snapshotted native resource descriptors queued so far, exposed only so unit tests can prove that mutating a
	/// UiResourceDesc after AddResource cannot change what was queued; production code should never need this.
	/// </summary>
	internal IReadOnlyList<Native.ResourceDesc> DebugResources
	{
		get
		{
			return m_resources;
		}
	}

	/// <summary>
	/// The already-snapshotted native style descriptors queued so far, exposed only so unit tests can prove that mutating a
	/// UiStyleDesc after AddStyle cannot change what was queued; production code should never need this.
	/// </summary>
	internal IReadOnlyList<Native.StyleDesc> DebugStyles
	{
		get
		{
			return m_styles;
		}
	}

	/// <summary>
	/// The already-snapshotted native template descriptors queued so far, exposed only so unit tests can prove that mutating a
	/// UiTemplateDesc after AddTemplate cannot change what was queued; production code should never need this.
	/// </summary>
	internal IReadOnlyList<Native.TemplateDesc> DebugTemplates
	{
		get
		{
			return m_templates;
		}
	}

	/// <summary>Decode 'length' UTF-8 bytes starting at 'offset' in the shared blob; used by unit tests to verify packed Text/Name/Description snapshots.</summary>
	internal string DebugDecodeBlobText(uint offset, uint length)
	{
		if (length == 0)
			return string.Empty;

		return Encoding.UTF8.GetString(m_blob, checked((int)offset), checked((int)length));
	}

	/// <summary>Convert a public control descriptor to its versioned ABI representation, packing its Text/Name/Description/Tooltip into the shared blob.</summary>
	private Native.ControlDesc ToNative(UiControlDesc control)
	{
		var (text_offset, text_length) = AddText(control.Text);
		var (name_offset, name_length) = AddText(control.Name);
		var (desc_offset, desc_length) = AddText(control.Description);
		var (tooltip_offset, tooltip_length) = AddText(control.Tooltip);
		var combo_item_offset = checked((uint)m_combo_box_items.Count);
		for (var i = 0; i != control.Items.Count; ++i)
		{
			// Item offsets refer to the same byte range as the control text.
			var (item_offset, item_length) = AddText(control.Items[i] ?? string.Empty);
			m_combo_box_items.Add(new Native.ComboBoxItem { m_text_offset = item_offset, m_text_length = item_length });
		}
		var combo_item_count = checked((uint)m_combo_box_items.Count - combo_item_offset);
		return new Native.ControlDesc
		{
			m_header = NativeHeader.Create<Native.ControlDesc>(),
			m_id = control.Id,
			m_parent_id = control.ParentId,
			m_type = control.Type,
			m_root_policy = control.RootPolicy,
			m_layout_mode = control.LayoutMode,
			m_template_id = control.TemplateId,
			m_style_id = control.StyleId,
			m_enabled = control.Enabled ? 1 : 0,
			m_visibility = control.Visibility,
			m_focusable = control.Focusable ? 1 : 0,
			m_validation_state = control.ValidationState,
			m_layout = ToNative(control.Layout),
			m_text_offset = text_offset,
			m_text_length = text_length,
			m_name_offset = name_offset,
			m_name_length = name_length,
			m_desc_offset = desc_offset,
			m_desc_length = desc_length,
			m_max_text_length = control.MaxTextLength,
			m_font_resource_id = control.FontResourceId,
			m_selected = control.Selected ? 1 : 0,
			m_value_sequence = control.ValueSequence,
			m_value = control.Value,
			m_is_indeterminate = control.IsIndeterminate ? 1 : 0,
			m_minimum = control.Minimum,
			m_maximum = control.Maximum,
			m_step = control.Step,
			m_masked = control.Masked ? 1 : 0,
			m_combo_item_offset = combo_item_offset,
			m_combo_item_count = combo_item_count,
			m_selected_index = control.SelectedIndex,
			m_max_visible_items = control.MaxVisibleItems,
			m_orientation = control.Orientation,
			m_text_align = control.TextAlign,
			m_tooltip_offset = tooltip_offset,
			m_tooltip_length = tooltip_length,
			m_tooltip_style_id = control.TooltipStyleId,
			m_tooltip_font_resource_id = control.TooltipFontResourceId,
			m_world = ToNative(control.World),
		};
	}

	/// <summary>Convert a public layout descriptor to its ABI representation.</summary>
	private static Native.LayoutParams ToNative(UiLayoutParams layout)
	{
		return new Native.LayoutParams
		{
			m_width = layout.Width,
			m_height = layout.Height,
			m_margin_left = layout.MarginLeft,
			m_margin_top = layout.MarginTop,
			m_margin_right = layout.MarginRight,
			m_margin_bottom = layout.MarginBottom,
			m_padding_left = layout.PaddingLeft,
			m_padding_top = layout.PaddingTop,
			m_padding_right = layout.PaddingRight,
			m_padding_bottom = layout.PaddingBottom,
			m_h_align = layout.HAlign,
			m_v_align = layout.VAlign,
			m_stack_spacing = layout.StackSpacing,
			m_canvas_x = layout.CanvasX,
			m_canvas_y = layout.CanvasY,
			m_scroll_offset_x = layout.ScrollOffsetX,
			m_scroll_offset_y = layout.ScrollOffsetY,
			m_h_fraction = layout.HFraction,
			m_v_fraction = layout.VFraction,
		};
	}

	/// <summary>Convert a public world-root descriptor to its ABI representation.</summary>
	private static Native.WorldRootParams ToNative(UiWorldRootParams world)
	{
		return new Native.WorldRootParams
		{
			m_anchor = world.Anchor,
			m_anchor_h = world.AnchorH,
			m_anchor_v = world.AnchorV,
			m_sizing = world.Sizing,
			m_world_units_per_dip = world.WorldUnitsPerDip,
			m_depth_offset = world.DepthOffset,
			m_occlusion_min_opacity = world.OcclusionMinOpacity,
			m_occlusion_fade_depth = world.OcclusionFadeDepth,
			m_occlusion_depth_bias = world.OcclusionDepthBias,
		};
	}
}
