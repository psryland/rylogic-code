using System;

namespace Rylogic.Gfx.UI;

/// <summary>Input and hit-test fields from one semantic node, independent of the context's text storage.</summary>
public readonly struct UiSemanticState
{
	public ControlId Id { get; }
	public ControlId ParentId { get; }
	public EControlType Role { get; }
	public ESemanticState State { get; }
	public ESemanticTextFlag TextFlags { get; }
	public Rect Bounds { get; }

	/// <summary>Copy only the fields needed for input routing.</summary>
	internal UiSemanticState(in Native.SemanticNode node)
	{
		// Do not retain any offsets into the context's text buffer.
		Id = node.m_id;
		ParentId = node.m_parent_id;
		Role = node.m_role;
		State = (ESemanticState)node.m_state_flags;
		TextFlags = (ESemanticTextFlag)node.m_text_flags;
		Bounds = node.m_bounds;
	}
}

/// <summary>Borrowed semantic nodes in snapshot order. Use on the context owner thread only, before the next Update or disposal.</summary>
public readonly ref struct UiSemanticView
{
	private readonly ReadOnlySpan<Native.SemanticNode> m_nodes;

	/// <summary>Borrow the populated portion of the context's snapshot.</summary>
	internal UiSemanticView(ReadOnlySpan<Native.SemanticNode> nodes)
	{
		// Leave all text in context storage.
		m_nodes = nodes;
	}

	/// <summary>Number of nodes in this snapshot.</summary>
	public int Length => m_nodes.Length;

	/// <summary>Copy the input state of a single node without decoding its text.</summary>
	public UiSemanticState this[int index]
	{
		get
		{
			// Only project the fields needed for input routing.
			return new UiSemanticState(in m_nodes[index]);
		}
	}
}

/// <summary>
/// One decoded automation-facing semantic node (the 'SemanticNode' EStructId), captured via UiContext.CaptureSemantics. This
/// snapshot persists until the next UiContext.Update call; it is not drained like UiEvent and carries no live UI-element identity.
/// </summary>
public sealed class UiSemanticNode
{
	/// <summary>The stable identity of the control this node describes.</summary>
	public ControlId Id { get; }

	/// <summary>The parent control's identity, or ControlId.None for a root.</summary>
	public ControlId ParentId { get; }

	/// <summary>The control's type, exposed here as an automation role.</summary>
	public EControlType Role { get; }

	/// <summary>The control's automation-facing name (ControlDesc.Name).</summary>
	public string Name { get; }

	/// <summary>The control's automation-facing description (ControlDesc.Description).</summary>
	public string Description { get; }

	/// <summary>The control's current automation-facing value text (for example a TextBox's accepted text).</summary>
	public string Value { get; }

	/// <summary>Normalized ProgressBar completion; meaningful only for that role and when IsIndeterminate is false.</summary>
	public float ProgressValue { get; }

	/// <summary>The accepted numeric value for a Slider role.</summary>
	public float RangeValue
	{
		get
		{
			// Slider and ProgressBar share the ABI's compact range-value slot.
			return ProgressValue;
		}
	}

	/// <summary>Whether a ProgressBar reports activity rather than measurable completion.</summary>
	public bool IsIndeterminate { get; }

	/// <summary>The inclusive minimum for a range-valued role.</summary>
	public float RangeMinimum { get; }

	/// <summary>The inclusive maximum for a range-valued role.</summary>
	public float RangeMaximum { get; }

	/// <summary>The positive proposal increment for a Slider role.</summary>
	public float RangeStep { get; }

	/// <summary>The control's current boolean automation state flags.</summary>
	public ESemanticState State { get; }

	/// <summary>The UI-Automation-style actions currently valid to perform on this control.</summary>
	public ESemanticAction SupportedActions { get; }

	/// <summary>Which of Caret/SelectionStart/SelectionEnd/CompositionStart/CompositionLength currently carry meaning.</summary>
	public ESemanticTextFlag TextFlags { get; }

	/// <summary>The live caret position (a UTF-8 byte offset within Value), meaningful only when TextFlags includes HasCaret.</summary>
	public uint Caret { get; }

	/// <summary>The start of a non-empty selection within Value, meaningful only when TextFlags includes HasSelection.</summary>
	public uint SelectionStart { get; }

	/// <summary>The end of a non-empty selection within Value, meaningful only when TextFlags includes HasSelection.</summary>
	public uint SelectionEnd { get; }

	/// <summary>The start of the live IME composition range within Value, meaningful only when TextFlags includes Composing.</summary>
	public uint CompositionStart { get; }

	/// <summary>The length of the live IME composition range within Value, meaningful only when TextFlags includes Composing.</summary>
	public uint CompositionLength { get; }

	/// <summary>The number of Unicode text units (extended grapheme clusters) in Value, matching ControlDesc's MaxTextLength convention.</summary>
	public uint ValueGraphemeCount { get; }

	/// <summary>The control's current screen-space bounds in DIPs.</summary>
	public Rect Bounds { get; }

	/// <summary>The transaction revision accepted at the time this snapshot was captured.</summary>
	public ulong AcceptedRevision { get; }

	/// <summary>A monotonic, per-control counter that changes whenever this node's semantic fields change.</summary>
	public ulong SemanticSequence { get; }

	/// <summary>Adopt one decoded semantic node snapshot.</summary>
	internal UiSemanticNode(ControlId id, ControlId parent_id, EControlType role, string name, string description, string value, ESemanticState state, ESemanticAction supported_actions, ESemanticTextFlag text_flags, uint caret, uint selection_start, uint selection_end, uint composition_start, uint composition_length, uint value_grapheme_count, Rect bounds, ulong accepted_revision, ulong semantic_sequence, float progress_value, bool is_indeterminate, float range_minimum = 0.0f, float range_maximum = 0.0f, float range_step = 0.0f)
	{
		// Retain the native semantic record as an immutable decoded snapshot.
		Id = id;
		ParentId = parent_id;
		Role = role;
		Name = name;
		Description = description;
		Value = value;
		ProgressValue = progress_value;
		IsIndeterminate = is_indeterminate;
		RangeMinimum = range_minimum;
		RangeMaximum = range_maximum;
		RangeStep = range_step;
		State = state;
		SupportedActions = supported_actions;
		TextFlags = text_flags;
		Caret = caret;
		SelectionStart = selection_start;
		SelectionEnd = selection_end;
		CompositionStart = composition_start;
		CompositionLength = composition_length;
		ValueGraphemeCount = value_grapheme_count;
		Bounds = bounds;
		AcceptedRevision = accepted_revision;
		SemanticSequence = semantic_sequence;
	}
}
