//*********************************************
// View3DUI
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Native engine implementation: owns the retained tree, layout cache, style resolver, input state
// machine, event queue, semantics/draw-packet caches for one owner-thread UI context. This is the
// single place that sequences those subsystems together (implementation-plan.md section 4.2); the
// C ABI in projects/rylogic/view3d-ui/dll only adds handle/thread validation around this class.
#include "pr/view3d-ui/engine.h"
#include "tree.h"
#include "layout.h"
#include "style.h"
#include "input.h"
#include "win32_input.h"
#include "events.h"
#include "semantics.h"
#include "draw_packet_builder.h"
#include "control_geometry.h"
#include "text_shaper.h"
#include "text_layout.h"
#include "text_unicode.h"
#include "tooltip.h"
#include "uia_bridge.h"

namespace pr::view3d::ui
{
	Config DefaultConfig()
	{
		// Bounded, deterministic defaults sized for the M2 demo vertical slice (section 9.2): a
		// few hundred controls with headroom, not an unbounded/production-scale document.
		return Config{
			StructHeader{ sizeof(Config), VIEW3D_UI_STRUCT_VERSION },
			/* max_controls */ 4096,
			/* max_roots */ 64,
			/* max_tree_depth */ 64,
			/* max_operations_per_transaction */ 4096,
			/* max_blob_bytes */ 1u << 20,
			/* max_templates */ 256,
			/* max_styles */ 256,
			/* max_resources */ 256,
			/* max_glyph_cache_bytes */ 1u << 24,
			/* max_glyph_cache_pages */ 16,
			/* max_generated_vertices */ 1u << 16,
			/* max_generated_indices */ 1u << 18,
			/* max_queued_events */ 1024,
			/* max_semantic_records */ 4096,
			/* max_transition_duration_ms */ 2000.0f,
		};
	}

	// Internal engine state; see the per-member comments below for how each subsystem's bounded
	// memory relates to Config and to the accepted tree (pruned after every TransactionApply).
	struct UiEngine::Impl
	{
		Config m_config;
		TreeModel m_tree;
		std::unordered_map<ControlId, Rect> m_layout;
		std::unordered_map<ControlId, RootPlacement> m_placements; // One per root, from the same Update() as m_layout
		std::vector<std::pair<ControlId, Rect>> m_popup_rects; // Popup geometry of every ComboBox, from the same Update() as m_layout
		StyleResolver m_styles;
		InputState m_input;
		TooltipState m_tooltip;
		EventQueue m_events;
		Win32InputTranslatorState m_win32_translator;
		HWND m_capture_hwnd = nullptr; // Only capture acquired through real window messages is owned here.
		SemanticSnapshot m_semantics;
		DrawPacket m_draw_packet;
		ViewportState m_viewport{};
		double m_time_ms = 0.0;
		std::uint64_t m_visual_sequence = 0;
		std::uint64_t m_rejected_revision_attempts = 0;
		std::uint32_t m_event_overflow_count = 0;
		std::uint32_t m_renderer_limit_frames = 0;
		EStatus m_last_failure_status = EStatus::Success;

		// Created on first use by TextHitContextOf, because a headless context (every ABI/logic
		// unit test) never asks a text question and must not pay for a DirectWrite factory - and,
		// more importantly, must not fail to construct on a machine where DirectWrite is absent.
		// Kept here rather than in the DLL's Renderer so pointer caret placement works identically
		// whether or not the context was ever attached to a window.
		std::unique_ptr<TextShaper> m_text_shaper;

		// The Windows UI Automation bridge for this context. It stays inert - publishing nothing
		// and costing nothing per frame - until an accessibility client sends the window a
		// WM_GETOBJECT, so a context nothing is observing pays only for this member.
		UiaBridge m_uia;

		explicit Impl(Config const& config)
			: m_config(config)
			, m_events(config.max_queued_events)
		{}

		// Release only this context's real window capture when reconciliation cancels its logical owner.
		void ReleaseUnavailableWindowCapture()
		{
			if (m_capture_hwnd == nullptr || m_input.m_captured_id != 0)
				return;

			if (GetCapture() == m_capture_hwnd)
				ReleaseCapture();

			m_capture_hwnd = nullptr;
		}
	};

	namespace
	{
		// The set of control ids currently accepted in 'tree', used to bound-prune every
		// per-control runtime cache (input focus/hover/capture/text-edits, style transitions)
		// after a transaction changes the tree shape (section 8: no unbounded growth).
		std::unordered_set<ControlId> LiveControlIds(TreeModel const& tree)
		{
			std::unordered_set<ControlId> live_ids;
			live_ids.reserve(tree.m_controls.size());
			for (auto const& [id, node] : tree.m_controls)
				live_ids.insert(id);

			return live_ids;
		}

		// Turn one InputTextPayload into the borrowed record the state machine consumes, after
		// checking the fields the ABI itself cannot express. A null pointer with a non-zero length
		// is rejected here rather than being read.
		InputTextRecord BorrowTextPayload(InputTextPayload const& payload)
		{
			if (payload.text_length != 0 && payload.text_utf8 == nullptr)
				throw EngineException(EStatus::InvalidArgument, "InputTextPayload: null text with non-zero length");

			return InputTextRecord{
				.text = std::string_view(payload.text_utf8 != nullptr ? payload.text_utf8 : "", payload.text_length),
				.caret = payload.caret,
				.selection_start = payload.selection_start,
				.selection_end = payload.selection_end,
			};
		}

		// Order in which the renderer draws root policies; a higher pass paints over a lower one.
		int PaintPass(ERootPolicy policy)
		{
			switch (policy)
			{
				case ERootPolicy::DepthTested: { return 0; }
				case ERootPolicy::OcclusionFaded: { return 1; }
				case ERootPolicy::Overlay: { return 2; }
				case ERootPolicy::Screen: { return 3; }
				case ERootPolicy::Count:
				default: { throw EngineException(EStatus::InternalError, "PaintPass: unknown root policy"); }
			}
		}
	}

	UiEngine::UiEngine(Config const& config)
		: m_impl(std::make_unique<Impl>(config))
	{}
	UiEngine::~UiEngine() = default;
	UiEngine::UiEngine(UiEngine&&) noexcept = default;
	UiEngine& UiEngine::operator=(UiEngine&&) noexcept = default;

	void UiEngine::TransactionApply(Transaction const& txn)
	{
		ValidateHeader<Transaction>(txn.header, "Transaction");

		// Snapshot the pre-transaction Tab order so a focus target removed/hidden/disabled by
		// this transaction can be reconciled relative to its former position (section 7.5).
		auto old_tab_order = ComputeTabOrder(m_impl->m_tree);

		TreeModel next;
		try
		{
			next = m_impl->m_tree.Apply(txn, m_impl->m_config);
		}
		catch (EngineException const& ex)
		{
			m_impl->m_rejected_revision_attempts++;
			m_impl->m_last_failure_status = ex.Status();
			throw; // the previously accepted tree is left completely unmodified
		}

		// The transaction is accepted from this point; commit it before any further bookkeeping
		// so a later failure (e.g. an event-queue overflow while reconciling focus) can never
		// roll back an already-valid revision.
		m_impl->m_tree = std::move(next);

		auto live_ids = LiveControlIds(m_impl->m_tree);
		m_impl->m_styles.Prune(live_ids);

		try
		{
			ReconcileInputAfterTransaction(m_impl->m_tree, old_tab_order, m_impl->m_input, m_impl->m_events, m_impl->m_tree.m_revision);
		}
		catch (EngineException const& ex)
		{
			m_impl->ReleaseUnavailableWindowCapture();
			if (ex.Status() == EStatus::QueueOverflow)
				m_impl->m_event_overflow_count++;
			m_impl->m_last_failure_status = ex.Status();
			throw;
		}
		m_impl->ReleaseUnavailableWindowCapture();

		// Reconcile every TextBox's local pending-edit state against the newly-accepted descriptor
		// text (acknowledge/normalize-or-reject/preserve) before pruning entries for controls this
		// transaction removed; this never emits events or throws, so it cannot roll back the commit.
		ReconcileTextEditsAfterTransaction(m_impl->m_tree, m_impl->m_input);
		m_impl->m_input.Prune(live_ids);
		m_impl->m_tooltip.Prune(m_impl->m_tree);
	}

	void UiEngine::Update(ViewportState const& viewport)
	{
		ValidateHeader<ViewportState>(viewport.header, "ViewportState");
		if (!std::isfinite(viewport.time_ms))
			throw EngineException(EStatus::InvalidArgument, "viewport time_ms must be finite");

		// A camera the host claims is valid must be usable for deterministic projection; rejecting
		// it here keeps ProjectWorldRoot a total function that only ever culls, never throws.
		ValidateCameraState(viewport.camera);

		// Recompute layout/semantics into locals first so a bounds failure (below) can never leave
		// m_impl's published snapshot inconsistent with itself: SemanticsCopy/SemanticCount promise
		// to reflect the most recent *successful* Update() call, and semantics.m_nodes.size() must
		// never be observable above max_semantic_records even transiently.
		auto placements = ComputeRootPlacements(m_impl->m_tree, viewport);
		auto layout = ComputeLayout(m_impl->m_tree, placements);
		auto semantics = BuildSemanticSnapshot(m_impl->m_tree, layout, placements, m_impl->m_input, m_impl->m_tree.m_revision);
		if (semantics.m_nodes.size() > m_impl->m_config.max_semantic_records)
			throw EngineException(EStatus::ResourceLimit, std::format("semantic snapshot has {} records, exceeding max_semantic_records {}", semantics.m_nodes.size(), m_impl->m_config.max_semantic_records));

		// Scroll the edited TextBox against this frame's layout, so the draw packet below and later pointer hits use the same text position.
		UpdateTextScroll(m_impl->m_tree, layout, TextHitContext{ .shaper = TextShaperOrNull(), .placements = &placements }, m_impl->m_input);

		// Every prior step succeeded; commit the whole observation (viewport/time/layout/semantics/
		// draw-packet) together so every accessor reflects one consistent host-time snapshot (section 9.3).
		m_impl->m_viewport = viewport;
		m_impl->m_time_ms = viewport.time_ms;
		m_impl->m_layout = std::move(layout);
		m_impl->m_placements = std::move(placements);
		m_impl->m_semantics = std::move(semantics);
		m_impl->m_visual_sequence++;

		// Snapshot every ComboBox's popup geometry with this layout, so a popup opened before the next Update is queried as it will be drawn,
		// even if later transactions change the combo's descriptor.
		m_impl->m_popup_rects.clear();
		for (auto const& node : m_impl->m_semantics.m_nodes)
		{
			// Only ComboBoxes have popups.
			if (node.role == EControlType::ComboBox)
				m_impl->m_popup_rects.emplace_back(node.id, ComboBoxPopupRect(m_impl->m_tree, m_impl->m_layout, m_impl->m_viewport, node.id));
		}

		m_impl->m_tooltip.Update(m_impl->m_tree, m_impl->m_input, m_impl->m_viewport, TextShaperOrNull(), m_impl->m_time_ms);
		m_impl->m_draw_packet = BuildDrawPacket(m_impl->m_tree, m_impl->m_layout, m_impl->m_placements, m_impl->m_styles, m_impl->m_input, m_impl->m_tooltip.m_view, m_impl->m_tree.m_revision, m_impl->m_visual_sequence, m_impl->m_time_ms, viewport.dpi, m_impl->m_viewport);

		// Republish the accessibility projection from the committed snapshot, on the owner thread,
		// after everything else has succeeded. This is a no-throw step so a UI Automation failure
		// can never reject a frame the engine has already accepted.
		m_impl->m_uia.Publish(m_impl->m_semantics, m_impl->m_viewport, m_impl->m_tree.m_revision);
	}

	std::int32_t UiEngine::ProcessWindowMessage(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam, LRESULT& result, std::int32_t& invalidate)
	{
		result = 0;
		invalidate = 0;

		// Accessibility messages are answered before any input translation, because neither is part
		// of the input vocabulary and both must work regardless of focus or composition state. This
		// is what removes the need for a separate registration entry point: the host already
		// forwards every raw message here.
		if (msg == WM_GETOBJECT)
		{
			return m_impl->m_uia.HandleGetObject(hwnd, wparam, lparam, m_impl->m_semantics, m_impl->m_viewport, m_impl->m_tree.m_revision, result);
		}
		if (msg == UiaActionMessageId())
		{
			// A semantic action marshalled from a COM worker thread. It runs here, on the owner
			// thread, through exactly the same control logic as translated input.
			auto const run = [this](SemanticActionRequest const& request) { return ApplySemanticAction(request); };
			return m_impl->m_uia.HandleActionMessage(hwnd, wparam, lparam, run, invalidate);
		}
		if (msg == WM_SETCURSOR && LOWORD(lparam) == HTCLIENT)
		{
			// Interactive controls choose only standard system cursors. Empty layout area is left
			// to the host window so View3DUI never overrides the scene's own cursor policy.
			auto const hover = m_impl->m_tree.m_controls.find(m_impl->m_input.m_hover_id);
			if (hover == m_impl->m_tree.m_controls.end() || hover->second.desc.enabled == 0)
				return 0;

			LPCTSTR cursor_id;
			switch (hover->second.desc.type)
			{
				case EControlType::TextBox: { cursor_id = IDC_IBEAM; break; }
				case EControlType::Button:
				case EControlType::Slider: { cursor_id = IDC_HAND; break; }
				case EControlType::Root:
				case EControlType::Panel:
				case EControlType::Text:
				case EControlType::ProgressBar:
				case EControlType::Count:
				default: { return 0; }
			}
			SetCursor(LoadCursor(nullptr, cursor_id));
			result = TRUE;
			return 1;
		}

		// The translator keeps its own view of whether a composition is running, but the state
		// machine is authoritative: focus can move, a control can leave the tree, and the
		// application can cancel an edit, all without the IME being told. Resynchronising here
		// means a follow-up IME message can never be translated against a stale assumption and
		// then rejected as an out-of-order record.
		auto const editable_focus = HasEditableFocus(m_impl->m_tree, m_impl->m_input);
		if (m_impl->m_input.m_composing_id != 0 && !editable_focus)
			CancelActiveComposition(m_impl->m_input);

		m_impl->m_win32_translator.composition_active = m_impl->m_input.m_composing_id != 0 ? 1 : 0;
		auto const was_composing = m_impl->m_input.m_composing_id != 0;

		auto translated = TranslateWindowMessage(hwnd, msg, wparam, lparam, m_impl->m_viewport, m_impl->m_time_ms, editable_focus, m_impl->m_win32_translator);
		if (translated.recognised == 0)
			return 0; // this message is not part of the UI input vocabulary; the host's own window procedure handles it unmodified

		auto previous_captured_id = m_impl->m_input.m_captured_id;

		// One message can imply several records - a WM_IME_COMPOSITION carrying both a result
		// string and a new composition string is the motivating case - so they are applied in the
		// order the translator produced them and their outcomes combined.
		auto consumed = false;
		auto invalidated = false;
		for (auto const& record : translated.inputs)
		{
			auto const payload = InputTextRecord{
				.text = record.text,
				.caret = record.caret,
				.selection_start = record.selection_start,
				.selection_end = record.selection_end,
			};
			auto const carries_text = InputKindCarriesText(record.input.kind);
			auto const step = DispatchNormalizedInput(record.input, carries_text ? &payload : nullptr);
			consumed = consumed || step.consumed;
			invalidated = invalidated || step.invalidate;
		}

		// The translator's flag follows whatever the records actually did, so the next message is
		// translated against the state machine's real composition state.
		m_impl->m_win32_translator.composition_active = m_impl->m_input.m_composing_id != 0 ? 1 : 0;

		// A click elsewhere, Tab, or focus loss abandons the composition on this side. The OS IME
		// still believes it is converting, so it is told to discard its composition string too;
		// otherwise the next keystroke would resume a conversion nothing is displaying.
		if (was_composing && m_impl->m_input.m_composing_id == 0 && m_impl->m_win32_translator.ime_composition_open != 0 && translated.place_ime_windows == 0)
			Win32CancelImeComposition(hwnd);

		// Apply message-driven OS capture changes after the logical capture target changes;
		// translation and deterministic injection never alter OS capture (section 7.2).
		Win32ApplyCaptureTransition(hwnd, previous_captured_id, m_impl->m_input.m_captured_id);
		m_impl->m_capture_hwnd = hwnd != nullptr && m_impl->m_input.m_captured_id != 0 && GetCapture() == hwnd ? hwnd : nullptr;

		// Likewise the IME's own windows: the translator asks for placement, and the real IMM call
		// happens here, against the caret the state machine has just settled on.
		if (translated.place_ime_windows != 0 && m_impl->m_input.m_focus_id != 0)
		{
			Rect caret_dip{};
			std::int32_t caret_valid = 0;
			CaretGeometry(m_impl->m_input.m_focus_id, caret_dip, caret_valid);
			if (caret_valid != 0)
				Win32PlaceImeWindows(hwnd, m_impl->m_viewport, caret_dip);
		}

		if (translated.handled != 0)
		{
			result = translated.result;
			invalidate = invalidated ? 1 : 0;
			return 1;
		}

		invalidate = invalidated ? 1 : 0;
		return consumed ? 1 : 0;
	}

	void UiEngine::InputInject(NormalizedInput const& input)
	{
		ValidateHeader<NormalizedInput>(input.header, "NormalizedInput");

		// A text-carrying kind has no meaning without its text, and silently treating it as empty
		// would turn a caller mistake into a plausible-looking edit.
		if (InputKindCarriesText(input.kind))
			throw EngineException(EStatus::InvalidArgument, "NormalizedInput: this input kind requires InputInjectText");

		DispatchNormalizedInput(input, nullptr);
	}

	void UiEngine::InputInjectText(NormalizedInput const& input, InputTextPayload const& payload)
	{
		ValidateHeader<NormalizedInput>(input.header, "NormalizedInput");
		ValidateHeader<InputTextPayload>(payload.header, "InputTextPayload");

		if (!InputKindCarriesText(input.kind))
			throw EngineException(EStatus::InvalidArgument, "InputTextPayload: this input kind carries no text");

		auto const record = BorrowTextPayload(payload);
		DispatchNormalizedInput(input, &record);
	}

	InputResult UiEngine::DispatchNormalizedInput(NormalizedInput const& input, InputTextRecord const* text_payload)
	{
		try
		{
			auto const hit_context = TextHitContext{ .shaper = TextShaperOrNull(), .placements = &m_impl->m_placements };
			auto const result = ProcessNormalizedInput(m_impl->m_tree, m_impl->m_layout, m_impl->m_viewport, input, text_payload, hit_context, m_impl->m_input, m_impl->m_events, m_impl->m_tree.m_revision);

			// The tooltip follows the pointer and dismissal from the same records the state machine accepted.
			m_impl->m_tooltip.ObserveInput(input);
			return result;
		}
		catch (EngineException const& ex)
		{
			if (ex.Status() == EStatus::QueueOverflow)
				m_impl->m_event_overflow_count++;

			m_impl->m_last_failure_status = ex.Status();
			throw;
		}
	}

	InputResult UiEngine::ApplySemanticAction(SemanticActionRequest const& request)
	{
		// Failure bookkeeping is applied exactly as it is for translated and injected input, so a
		// rejected accessibility action is visible through the same Diagnostics surface.
		try
		{
			return pr::view3d::ui::ApplySemanticAction(m_impl->m_tree, request, m_impl->m_input, m_impl->m_events, m_impl->m_tree.m_revision);
		}
		catch (EngineException const& ex)
		{
			if (ex.Status() == EStatus::QueueOverflow)
				m_impl->m_event_overflow_count++;

			m_impl->m_last_failure_status = ex.Status();
			throw;
		}
	}

	UiaBridge& UiEngine::Uia()
	{
		return m_impl->m_uia;
	}

	TextShaper* UiEngine::TextShaperOrNull()
	{
		// Text measurement is only ever needed once a control actually holds text, so the
		// DirectWrite factory is created on first demand. A machine without DirectWrite degrades
		// to end-of-text caret placement rather than failing every pointer press.
		if (m_impl->m_text_shaper != nullptr)
			return m_impl->m_text_shaper.get();

		try
		{
			m_impl->m_text_shaper = std::make_unique<TextShaper>();
		}
		catch (EngineException const& ex)
		{
			if (ex.Status() != EStatus::InternalError)
				throw;

			m_impl->m_last_failure_status = ex.Status();
			return nullptr;
		}

		return m_impl->m_text_shaper.get();
	}

	void UiEngine::TooltipSet(ControlId root_id, std::uint64_t key, std::string_view text_utf8)
	{
		// Clearing needs no root, so a host can clear after removing its root.
		if (key == 0)
		{
			m_impl->m_tooltip.SetApp(0, 0, {});
			return;
		}

		// The root supplies the tooltip's style and font, so it must be an accepted Root.
		auto const root_it = m_impl->m_tree.m_controls.find(root_id);
		if (root_it == m_impl->m_tree.m_controls.end() || root_it->second.desc.type != EControlType::Root)
			throw EngineException(EStatus::InvalidArgument, std::format("TooltipSet: {} is not an accepted root", root_id));
		if (!Utf8Validate(text_utf8))
			throw EngineException(EStatus::InvalidArgument, "TooltipSet: text is not valid UTF-8");

		m_impl->m_tooltip.SetApp(root_id, key, text_utf8);
	}

	Vec2 UiEngine::TextMeasure(ResourceId font_resource_id, std::string_view text_utf8)
	{
		// Reject a missing or non-font resource rather than silently measuring in the default font.
		if (font_resource_id != 0)
		{
			auto const resource_it = m_impl->m_tree.m_resources.find(font_resource_id);
			if (resource_it == m_impl->m_tree.m_resources.end() || resource_it->second.desc.kind != EResourceKind::Font)
				throw EngineException(EStatus::InvalidArgument, std::format("TextMeasure: {} is not an accepted font resource", font_resource_id));
		}
		if (!Utf8Validate(text_utf8))
			throw EngineException(EStatus::InvalidArgument, "TextMeasure: text is not valid UTF-8");

		auto* const shaper = TextShaperOrNull();
		if (shaper == nullptr)
			throw EngineException(EStatus::InternalError, "TextMeasure: text shaping is not available on this machine");

		// Measure with the same font resolution and layout the renderer uses, so a control sized from the result fits its drawn text.
		auto const font = ResolveControlFont(m_impl->m_tree, font_resource_id);
		return Vec2{ shaper->LayoutWidth(font.family, font.size, text_utf8), shaper->LayoutHeight(font.family, font.size, text_utf8) };
	}

	void UiEngine::CaretGeometry(ControlId control_id, Rect& out_caret_dip, std::int32_t& out_valid)
	{
		out_caret_dip = Rect{ 0.0f, 0.0f, 0.0f, 0.0f };
		out_valid = 0;

		auto const node_it = m_impl->m_tree.m_controls.find(control_id);
		if (node_it == m_impl->m_tree.m_controls.end() || node_it->second.desc.type != EControlType::TextBox)
			return;

		// A caret only exists where text can be entered, and an IMM candidate window must never be
		// anchored to a control the user is not typing into.
		auto const& node = node_it->second;
		if (node.desc.enabled == 0 || m_impl->m_input.m_focus_id != control_id)
			return;

		auto const layout_it = m_impl->m_layout.find(control_id);
		if (layout_it == m_impl->m_layout.end())
			return;

		auto* const shaper = TextShaperOrNull();
		if (shaper == nullptr)
			return;

		// Measured from exactly the string the renderer draws - the pending edit with any active
		// composition spliced in - so the candidate window tracks the composition as it grows. A
		// focused control that has not been edited yet still has a caret, at the start of the
		// application's own text.
		auto const edit_it = m_impl->m_input.m_text_edits.find(control_id);
		auto const has_edit = edit_it != m_impl->m_input.m_text_edits.end() && edit_it->second.initialized != 0;
		auto const display = has_edit ? DisplayTextOf(node.desc, edit_it->second) : node.desc.masked != 0 ? MaskedTextOf(node.text) : node.text;
		auto const caret_offset = has_edit ? DisplayRangesOf(node.desc, edit_it->second).caret : 0u;
		auto const scroll_dip = has_edit ? edit_it->second.scroll_dip : 0.0f;
		auto const scale = ControlScale(m_impl->m_tree, &m_impl->m_placements, control_id);
		auto const font = ResolveControlFont(m_impl->m_tree, node.desc.font_resource_id);
		auto const placement = TextPlacementFor(node.desc);

		// The caret rectangle must be the one the renderer paints, so it is measured from the same
		// shaped layout and placed with the same vertical formula rather than an approximation.
		// CaretAt already answers the empty-string case from the resolved font's metrics.
		auto const measured = shaper->CaretAt(font.family, font.size * scale, display, caret_offset);
		auto const layout_height = shaper->LayoutHeight(font.family, font.size * scale, display);
		auto const text_rect = TextRectOf(m_impl->m_tree, node, layout_it->second, scale);
		out_caret_dip = Rect{
			text_rect.x + placement.inset_dip * scale - scroll_dip + measured.x,
			TextOriginYDip(text_rect.y, text_rect.h, layout_height) + measured.y,
			1.0f,
			measured.height,
		};
		out_valid = 1;
	}

	// Return the reconciled target without requiring a new layout.
	ControlId UiEngine::FocusedControl() const
	{
		// Input owns focus even before the next semantic snapshot.
		return m_impl->m_input.m_focus_id;
	}

	// Return only routing fields, never offsets into the semantic text blob.
	SemanticNode UiEngine::HitTest(float x, float y, std::span<ControlId const> excluded_parents) const
	{
		// Use the popup geometry captured by the last Update for the live open ComboBox, so the query matches what was drawn.
		auto const& impl = *m_impl;
		auto const open_combo_id = impl.m_input.m_open_combo_id;
		auto const popup_it = open_combo_id != 0 ? std::ranges::find(impl.m_popup_rects, open_combo_id, &std::pair<ControlId, Rect>::first) : impl.m_popup_rects.end();
		auto const popup = popup_it != impl.m_popup_rects.end() ? popup_it->second : Rect{};
		auto const contains = [x, y](Rect const& b)
		{
			// Adjacent controls share an edge, not a pixel.
			return x >= b.x && y >= b.y && x < b.x + b.w && y < b.y + b.h;
		};

		// Scan roots in tree order, keeping the hit painted last. The renderer draws roots in policy passes, and within a pass in tree order,
		// so a later hit replaces an earlier one only when its pass is not earlier. Disabled controls can still cover the scene.
		auto const* hit = static_cast<SemanticNode const*>(nullptr);
		auto const* popup_hit = static_cast<SemanticNode const*>(nullptr);
		auto hit_pass = -1;
		auto popup_pass = -1;
		auto root_pass = 0;
		auto root_culled = false;
		for (auto const& node : impl.m_semantics.m_nodes)
		{
			// A root sets the paint pass and culling for the subtree that follows it. A culled root draws nothing, so its subtree cannot be hit.
			if (node.role == EControlType::Root)
			{
				auto const placement = impl.m_placements.find(node.id);
				root_culled = placement != impl.m_placements.end() && placement->second.visible == 0;
				root_pass = placement != impl.m_placements.end() ? PaintPass(placement->second.policy) : PaintPass(ERootPolicy::Screen);
				continue;
			}
			if (root_culled || !(node.state_flags & static_cast<std::uint32_t>(ESemanticState::Visible)))
				continue;

			if (std::ranges::find(excluded_parents, node.parent_id) != excluded_parents.end())
				continue;

			// The popup is drawn after every root in its owner's pass, so remember it separately and rank it against ordinary hits at the end.
			if (node.id == open_combo_id && contains(popup))
			{
				popup_hit = &node;
				popup_pass = root_pass;
				continue;
			}
			if (contains(node.bounds) && root_pass >= hit_pass)
			{
				hit = &node;
				hit_pass = root_pass;
			}
		}

		// The popup covers ordinary hits in its own or an earlier pass, but a control in a later pass is painted above it.
		auto bounds = hit != nullptr ? hit->bounds : Rect{};
		if (popup_hit != nullptr && popup_pass >= hit_pass)
		{
			hit = popup_hit;
			bounds = popup;
		}
		if (hit == nullptr)
			return {};

		return SemanticNode{.header = hit->header, .id = hit->id, .parent_id = hit->parent_id, .role = hit->role, .state_flags = hit->state_flags, .text_flags = hit->text_flags, .bounds = bounds};
	}

	std::uint32_t UiEngine::EventCount() const
	{
		return m_impl->m_events.Count();
	}

	std::uint32_t UiEngine::EventPayloadBytesPending() const
	{
		return m_impl->m_events.PayloadBytesPending();
	}

	void UiEngine::EventsCopy(std::span<Event> events, std::span<std::byte> payload_blob)
	{
		m_impl->m_events.Copy(events, payload_blob);
	}

	std::uint32_t UiEngine::SemanticCount() const
	{
		return static_cast<std::uint32_t>(m_impl->m_semantics.m_nodes.size());
	}

	std::uint32_t UiEngine::SemanticTextBytesPending() const
	{
		return static_cast<std::uint32_t>(m_impl->m_semantics.m_text_blob.size());
	}

	void UiEngine::SemanticsCopy(std::span<SemanticNode> nodes, std::span<char> text_blob)
	{
		auto const& snapshot = m_impl->m_semantics;
		if (nodes.size() < snapshot.m_nodes.size())
			throw EngineException(EStatus::BufferTooSmall, std::format("SemanticsCopy: caller buffer holds {} nodes but {} are pending", nodes.size(), snapshot.m_nodes.size()));
		if (text_blob.size() < snapshot.m_text_blob.size())
			throw EngineException(EStatus::BufferTooSmall, std::format("SemanticsCopy: caller text buffer holds {} bytes but {} are pending", text_blob.size(), snapshot.m_text_blob.size()));

		// Semantics is a persistent read-only snapshot of the most recent Update() call (unlike
		// the event queue), so repeated queries against unchanged state return identical data.
		std::copy(snapshot.m_nodes.begin(), snapshot.m_nodes.end(), nodes.begin());
		if (!snapshot.m_text_blob.empty())
			std::memcpy(text_blob.data(), snapshot.m_text_blob.data(), snapshot.m_text_blob.size());
	}

	Diagnostics UiEngine::DiagnosticsGet() const
	{
		return Diagnostics{
			StructHeader{ sizeof(Diagnostics), VIEW3D_UI_STRUCT_VERSION },
			m_impl->m_tree.m_revision,
			m_impl->m_rejected_revision_attempts,
			static_cast<std::uint32_t>(m_impl->m_tree.m_controls.size()),
			m_impl->m_events.Count(),
			m_impl->m_event_overflow_count,
			static_cast<std::uint32_t>(m_impl->m_semantics.m_nodes.size()),
			m_impl->m_last_failure_status,
			m_impl->m_renderer_limit_frames,
		};
	}

	DrawPacket const& UiEngine::DrawPackets() const
	{
		return m_impl->m_draw_packet;
	}

	void UiEngine::NotifyRendererStatus(EStatus status)
	{
		// Record the failure, and count exhausted atlas space separately because later failures overwrite the last status.
		m_impl->m_last_failure_status = status;
		if (status == EStatus::ResourceLimit)
			++m_impl->m_renderer_limit_frames;
	}
}
