import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const page = readFileSync(new URL("../wwwroot/index.html", import.meta.url), "utf8");

// Exercise the page's actual functions with deterministic audio, network and DOM boundaries.
function Context(names, globals)
{
	const context = vm.createContext({ ...globals, structuredClone, setTimeout, clearTimeout, AbortController });
	for (const name of names)
	{
		const source = page.match(new RegExp(`^(?:async )?function ${name}\\([^]*?^}`, "m"))?.[0];
		assert.ok(source, `Missing page function ${name}`);
		vm.runInContext(source, context);
	}
	return context;
}

// Let each test choose precisely when an asynchronous operation completes.
function Deferred()
{
	let resolve;
	const promise = new Promise(done => { resolve = done; });
	return { promise, resolve };
}

test("random play discards a cue from a stopped session and skips ticks during decode", async () =>
{
	const decode = Deferred();
	let voices = 0;
	const context = Context(["scatter_cue", "scatter_stop"], {
		scatter_timer: 0, scatter_generation: 0, scatter_loading: false, scatter_voices: new Set(), sel_id: "a",
		scatter_schedule() {}, show_scatter() {}, variants_of: () => [{ id: "v1", status: "accepted" }],
		url_of: () => "/audio", buffer_for: () => decode.promise,
		ctx: { resume: async () => {}, createBufferSource() { ++voices; } },
	});
	const old = context.scatter_cue();
	await context.scatter_cue();
	context.scatter_stop();
	context.scatter_timer = 0;
	decode.resolve({ buf: {}, rms: 1 });
	await old;
	assert.equal(voices, 0);
	assert.equal(context.scatter_loading, false);
});

test("random play starts only one voice when several ticks share an uncached recording", async () =>
{
	const decode = Deferred();
	let voices = 0;
	const context = Context(["scatter_cue"], {
		scatter_timer: 0, scatter_generation: 0, scatter_loading: false, scatter_voices: new Set(), sel_id: "a",
		scatter_schedule() {}, show_scatter() {}, variants_of: () => [{ id: "v1", status: "accepted" }],
		url_of: () => "/audio", buffer_for: () => decode.promise,
		document: { getElementById: () => ({ checked: false }), querySelector: () => null }, CSS: { escape: x => x },
		ctx: {
			resume: async () => {}, destination: {},
			createGain: () => ({ gain: {}, connect() {} }),
			createBufferSource: () => ({ connect() {}, start() { ++voices; } }),
		},
	});
	const first = context.scatter_cue();
	await context.scatter_cue();
	await context.scatter_cue();
	decode.resolve({ buf: {}, rms: 1 });
	await first;
	assert.equal(voices, 1);
});

test("split waits for an in-flight save and a newer debounced edit before previewing", async () =>
{
	const first = Deferred(), second = Deferred();
	const calls = [];
	const context = Context(["flush_recipe", "split_open"], {
		edit_timer: 1, edit_save: first.promise, edit: { id: "a", variant: "v1" }, edit_recipe: [{ step: "trim", start: 2 }],
		post: body => { calls.push(body); return second.promise; },
		split_dlg: {}, document: { getElementById: () => ({ showModal() { calls.push("open"); } }) },
		SPLIT_DEFAULTS: {}, SPLIT_SETTINGS_KEY: "test", localStorage: { getItem: () => null },
		show_split_settings() {}, draw_split() {}, split_request() { calls.push("preview"); },
	});
	const opening = context.split_open("a", "v1");
	assert.equal(calls.length, 0);
	first.resolve({});
	await Promise.resolve();
	await Promise.resolve();
	assert.equal(calls[0].recipe[0].start, 2);
	assert.equal(calls.includes("preview"), false);
	second.resolve({});
	await opening;
	assert.equal(calls.at(-1), "preview");
});

test("redrawing stale split settings keeps Split disabled and debounce invalidates an older reply", async () =>
{
	const preview = Deferred();
	const button = {};
	const settings = { lead: 0.1 };
	const canvas = { clientWidth: 100, clientHeight: 50, getContext: () => new Proxy({}, { get: () => () => {} }) };
	const context = Context(["draw_split", "split_request", "split_fetch"], {
		split_dlg: { preview: { clips: [[0, 1]], seconds: 1, peak: 0, floor: -80, threshold: -40, levels: [-80, 0] }, sent: { lead: 0.1, range_db: 40 } },
		SPLIT_DEFAULTS: { lead: 0.1 }, split_settings: () => ({ ...settings }),
		document: { getElementById: id => id === "sd_canvas" ? canvas : button }, window: { devicePixelRatio: 1 },
		show_split_status() {}, fetch: () => preview.promise,
	});
	const fetching = context.split_fetch();
	settings.lead = 0.2;
	context.split_request(60_000);
	context.draw_split();
	assert.equal(button.disabled, true);
	preview.resolve({ json: async () => ({ clips: [[0, 0.5]], seconds: 1 }) });
	await fetching;
	assert.equal(context.split_dlg.sent.lead, 0.1);
	clearTimeout(context.split_dlg.timer);
});

test("the recipe split button follows polling state without rebuilding the editor", () =>
{
	const elements = Object.fromEntries(["recipestate", "editstate", "splitstate", "splitclips"].map(id => [id, {}]));
	const variant = { source: "original", split: { pending: true } };
	const context = Context(["update_recipe_state"], {
		document: { getElementById: id => elements[id] }, edit: { id: "a", variant: "v1" },
		variant_of: () => variant, import_key: () => "same", recipe_import_key: "same", edit_timer: null,
		state: { editor: { name: "Editor" } }, esc: x => x,
	});
	context.update_recipe_state();
	assert.equal(elements.splitclips.disabled, true);
	variant.split = { notice: "Done" };
	context.update_recipe_state();
	assert.equal(elements.splitclips.disabled, false);
});

test("closing the split dialog or starting another audition cancels a pending audition", async () =>
{
	const decode = Deferred();
	let voices = 0;
	const context = Context(["split_audition", "split_stop_voice"], {
		split_dlg: { preview: { clips: [[0, 1]], seconds: 1, render_url: "/audio" }, audition: 0 },
		stop() {}, buffer_for: () => decode.promise,
		document: { getElementById: () => ({ open: true }) },
		ctx: { resume: async () => {}, destination: {}, createBufferSource: () => ({ connect() {}, start() { ++voices; } }) },
	});
	const click = { offsetX: 10, currentTarget: { clientWidth: 100 } };
	const old = context.split_audition(click);
	const latest = context.split_audition(click);
	decode.resolve({ buf: {} });
	await Promise.all([old, latest]);
	assert.equal(voices, 1);
	context.split_dlg.voice = null;
	const closing = context.split_audition(click);
	context.split_stop_voice();
	await closing;
	assert.equal(voices, 1);
});

for (const input of ["source", "recipe"])
{
	test(`split preview refreshes after a polled ${input} change, but not a status change`, async () =>
	{
		const pending = Deferred();
		const button = {};
		const dialog = { open: true };
		const canvas = { clientWidth: 100, clientHeight: 50, getContext: () => new Proxy({}, { get: () => () => {} }) };
		const preview = { clips: [[0, 1]], seconds: 1, peak: 0, floor: -80, threshold: -40, levels: [-80, 0] };
		const initial = { preps: { a: [{ id: "v1", origin: "original", source: "old", recipe: [], status: "candidate" }] }, pending: [], publish: { waiting: [], running: [] } };
		let stops = 0;
		const context = Context(["adopt_state", "variants_of", "variant_of", "split_request", "split_fetch", "split_stop_voice", "draw_split"], {
			state: structuredClone(initial), state_json: JSON.stringify(initial), poll_timer: null, render_deferred: false,
			split_dlg: { id: "a", variant: "v1", preview, sent: { range_db: 40 }, audition: 0, voice: { stop() { ++stops; } } },
			SPLIT_DEFAULTS: { range_db: 40 }, split_settings: () => ({ range_db: 40 }),
			document: { getElementById: id => id === "splitdlg" ? dialog : id === "sd_canvas" ? canvas : button },
			window: { devicePixelRatio: 1 }, render() {}, follow_live_url() {}, show_split_status() {}, fetch: () => pending.promise,
		});
		const fetching = context.split_fetch();
		const old_abort = context.split_dlg.abort;
		const updated = structuredClone(initial);
		updated.preps.a[0].status = "accepted";
		context.adopt_state(updated, true);
		assert.equal(context.split_dlg.preview, preview);
		assert.equal(old_abort.signal.aborted, false);
		const changed = structuredClone(updated);
		changed.preps.a[0][input] = input === "source" ? "edited" : [{ step: "gain", db: -6 }];
		context.adopt_state(changed, true);
		clearTimeout(context.split_dlg.timer);
		assert.equal(old_abort.signal.aborted, true);
		assert.equal(context.split_dlg.preview, null);
		assert.equal(button.disabled, true);
		assert.equal(stops, 1);
		pending.resolve({ json: async () => ({ ...preview, seconds: 2 }) });
		await fetching;
		assert.equal(context.split_dlg.preview, null);
		await context.split_fetch();
		assert.equal(context.split_dlg.preview.seconds, 2);
		assert.equal(button.disabled, false);
	});
}

// A minimal DOM element with enough behaviour for the sound list.
function FakeElement(document, tag)
{
	return {
		tag, children: [], dataset: {}, attributes: {}, parent: null, html: "",
		get innerHTML() { return this.html; },
		set innerHTML(value) { this.html = value; this.children = []; },
		setAttribute(name, value) { this.attributes[name] = value; },
		appendChild(child) { child.parent = this; this.children.push(child); return child; },
		insertAdjacentHTML() {},
		focus() { document.activeElement = this; },
		contains(node) { for (; node; node = node.parent) if (node === this) return true; return false; },
	};
}

test("sound list sections toggle from a focusable disclosure button that keeps focus and Space across redraws", () =>
{
	// Two sections, one collapsed, in a fake document
	const document = { activeElement: null };
	const list = FakeElement(document, "div"), filter = { value: "" };
	document.getElementById = id => id === "ids" ? list : filter;
	document.createElement = tag => FakeElement(document, tag);
	const saved = [];
	const context = Context(["render_ids", "toggle_section"], {
		document, state: { ids: [{ id: "a", section: "Birds" }, { id: "b", section: "Wind" }] }, collapsed_sections: new Set(["Wind"]),
		localStorage: { setItem: (_, value) => saved.push(value) }, sel_id: null, POOL: "pool",
		pool_origins: () => ({ open: [], not_useful: [] }), variants_of: () => [], esc: x => x, select_id() {},
	});
	const disclosure = section => list.children.find(x => x.tag === "h3" && x.children[0].dataset.section === section).children[0];

	// Each heading holds a button that reports its expanded state
	context.render_ids();
	assert.equal(disclosure("Birds").tag, "button");
	assert.equal(disclosure("Birds").type, "button");
	assert.equal(disclosure("Birds").attributes["aria-expanded"], "true");
	assert.equal(disclosure("Wind").attributes["aria-expanded"], "false");

	// Space on the button stays away from the document's playback shortcut, other keys still bubble
	let stopped = 0;
	disclosure("Wind").onkeydown({ code: "Space", stopPropagation: () => ++stopped });
	disclosure("Wind").onkeydown({ code: "Enter", stopPropagation: () => ++stopped });
	assert.equal(stopped, 1);

	// Activating the focused button expands the section and gives focus to the redrawn button
	disclosure("Wind").focus();
	disclosure("Wind").onclick();
	assert.equal(disclosure("Wind").attributes["aria-expanded"], "true");
	assert.equal(document.activeElement, disclosure("Wind"));
	assert.deepEqual(saved, ["[]"]);
});
