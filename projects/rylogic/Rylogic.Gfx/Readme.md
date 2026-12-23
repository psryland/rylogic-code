# Rylogic.Gfx

This assembly is an interop wrapper for the native View3d dll

## Graphics device diagnostics

D3D12 diagnostics belong to the whole process, not to a device or renderer. Enabling the D3D12 debug layer removes
every device that already exists, so the diagnostics are configured once, before any component creates a device, and
cannot change afterwards. Native code sets them with `pr::compute::ConfigureD3D12Diagnostics`; a later request for a
different setting throws.

Set `VIEW3D_DEVICE_DEBUG=1` before the first `View3d.Create()` (native `View3D_Initialise`) to opt into graphics
device diagnostics for a test or investigation. Unset or `0` leaves the diagnostics as the host process configured
them (off by default), including in Debug builds. Other values fail initialization before adapter/DXGI factory creation.
The View3D context reads this setting once at construction; changing the environment does not change an existing device.
Use a fresh process when changing policy.

The switch enables the D3D12 debug layer (with the matching DXGI and D3D11 diagnostics), device-removal
breadcrumbs/page-fault reporting, and error breaks (warning breaks only when a debugger is attached). It does not
change ordinary Debug assertions, contracts, or error reporting. GPU-based validation is not enabled by this switch;
native hosts can request it with `ED3D12Diagnostics::GpuBasedValidation`. Physics and other components that create
their own compute devices use the same process diagnostics.

Set `VIEW3D_DEVICE_REMOVED_DIAGNOSTICS=1` to record only device-removal breadcrumbs and page-fault data (DRED), without
the debug layer. It costs little, so it suits Debug game runs where a GPU fault must be traced to the command list and
resource that caused it. It accepts the same values, is read at the same time, and is implied by `VIEW3D_DEVICE_DEBUG=1`.
Native callers use `ED3D12Diagnostics::DeviceRemovedData`.

## Procedural surface materials

`View3d.ProceduralSurface` adds GPU-evaluated albedo, UV-free normal perturbation, and roughness to an ordinary
PBR nugget. It samples deterministic 3D value noise from object or world coordinates, so it does not allocate,
generate, tile, or wrap a `Texture2D`. The five `Soil`, `Grass`, `Sand`, `Rock`, and `Snow` presets are editable
parameter factories rather than renderer or application semantics.

```csharp
var surface = View3d.ProceduralSurface.Preset(View3d.EProceduralSurfacePreset.Rock);
surface.m_feature_scale = 2.5f;
surface.m_seed = 0x12345678;
surface.m_coordinate_space = View3d.EProceduralCoordinateSpace.World;
surface.m_coordinate_origin = new v4(1000000, 0, 0, 1);
surface.m_colour0 = new Colour32(0xFF202428);
surface.m_colour1 = new Colour32(0xFF495057);
surface.m_colour2 = new Colour32(0xFF737B80);
surface.m_colour3 = new Colour32(0xFFB3B5AE);
surface.m_normal_strength = 0.65f;
surface.m_roughness_min = 0.5f;
surface.m_roughness_max = 0.9f;

// 'geometry' can be any ordinary View3D object; no authored UV or tangent stream is required.
geometry.NuggetProceduralSurface = surface;
```

The caller owns feature scale, seed, coordinate frame and origin, anisotropic axis scale, palette, normal strength,
and roughness range. World coordinates are continuous across meshes whose transforms describe the same world
positions. Object coordinates intentionally move with each object. Translation is split into a wrapped 32-bit
lattice cell plus a small fractional coordinate before upload; set `m_coordinate_origin` near very large working
coordinates to preserve local detail. The hash domain repeats only after `2^32` lattice cells per axis.

An optional near detail layer adds finer bumps close to the camera. It changes normals only and is unwarped. Set
`m_near_feature_scale` to its cell size, and `m_near_normal_strength` to its bump height, which should stay in
proportion to the near scale. The layer is at full strength closer than `m_near_fade_start` (world distance from
the camera), fades out smoothly by `m_near_fade_end`, and is not evaluated beyond it. A near strength of zero
(the preset default) turns it off. Because it depends on camera distance, a surface with the near layer is not
camera-invariant.

Forward opaque/alpha rendering and its reflection-attribute side buffer evaluate all three channels. Shadow-map
and ray-cast paths retain their geometry behavior because neither shades visible material channels. Deferred
G-buffer/direct-lighting and DXR secondary-hit material shading reject procedural surfaces with a View3D diagnostic
rather than silently substituting a different surface. Camera-visible raster output remains usable while ray
tracing is disabled.

The native ABI exposes `View3D_ProceduralSurfacePreset`,
`View3D_ObjectNuggetProceduralSurfaceGet/Set/Clear`, `pr::view3d::ProceduralSurface`, and matching preset/coordinate
enums. Assignment promotes an ordinary nugget material to PBR while retaining its base colour and any compatible
roughness/two-sided components. The material is model-owned, matching the existing nugget tint/flag APIs, so the
assignment affects every instance sharing that model.
Assignment preserves alpha blending when promoting an ordinary transparent nugget. Materials with custom shader
overlays are rejected because replacing those stages with the stock PBR shader would silently discard caller code.

## Procedural atmosphere

`View3d.ProceduralSky` owns a Z-up GPU sky shared with native `pr::game_systems::ProceduralSky`
(`pr/game-systems/sky/procedural_sky.h`). Create it after `View3d.Create()`, add its `Skybox` object to a window,
and remove that object before disposing the sky. Creation, `Update`, `Blend`, rendering and disposal must be sequenced
on the render owner; the View3d context must outlive the sky.

```csharp
using var sky = new View3d.ProceduralSky("Atmosphere", new v4(0.4f, 0.6f, 1, 0), new v4(1, 0.95f, 0.85f, 1), 1);
window.AddObject(sky.Skybox);
// Before the next render, update direction toward the sun, linear RGB colour, and nonnegative intensity.
sky.Update(new v4(1, 0, 0, 0), new v4(1, 0.5f, 0.2f, 1), 0.5f);
window.Render();
window.RemoveObject(sky.Skybox);
```

The shared shader covers daylight, twilight, night, a sun disc and halo, and the below-horizon fade.
It uses precompiled renderer shader bytecode and one persistent background triangle, with only a small parameter
upload per draw. No CPU image generation, intermediate texture files, runtime shader compiler, or sky-specific render loop is needed.
Perspective and orthographic cameras are supported; object transforms and camera translation do not move the sky.
It renders at far depth after opaque geometry without writing depth.

`sky.Blend(background, weight, world_to_sky, world_to_background)` optionally blends a `View3d.CubeMap` into the
atmosphere in that same draw. Weight 0 is exactly the cubemap and weight 1 is exactly the atmosphere; the shader
interpolates linear RGB before output encoding. The caller owns timing and easing. The two finite orthonormal
matrices rotate current scene directions into the atmosphere's and cubemap's world frames; translation and scale
are not accepted. The cubemap's own `m_cube2w` orientation is also respected. Independent direction frames let a
caller change scene coordinates without rotating either background. The native sky retains the source texture
even if its managed wrapper is disposed. `Blend(null, 1, ..., ...)` releases that reference and selects the standalone
atmosphere. Invalid weights, rotations, or disposed wrappers are rejected without changing the previous state.
The blend uses a dedicated descriptor binding, leaving material textures and the reflection environment untouched.

`ProceduralSkySettings` also sets the cloud cover, wind, time and lightning. The low cloud layer is drawn as a slab of
cloud with a short ray march through its thickness, lit by the sun through the cloud above each point, so it looks
solid from below; the mid and high layers are thin sheets. The mid layer spreads and thickens slowly, reaching its full
extent and density at 70% cover. The high (cirrus) layer appears only in strong wind, fading in from 15 to 25 m/s.
The clear sky is a deep blue overhead in daylight, paling toward the horizon; the deep blue fades out as the sun drops
below about 30 degrees, so twilight colours are unchanged. The camera is expected to stay below the clouds.
Each frame offsets the march samples differently, and the window blends the low cloud with the previous frames through
a half-resolution history that follows the camera and the cloud drift, so a few samples per pixel look smooth. A sudden
change, such as a cut to a new view, shows a few frames of fine grain while the history refills; environment map
captures draw each frame on its own.
While the sky's object is visible, its low and mid clouds also shade the scene's directional light that shines from
the sky's sun (`CloudShadowStrength`, 0 to 1, default 1 in `ProceduralSkySettings.Default`). The forward lighting uses
the same cloud field as the sky, so the shadows match the visible clouds and drift with them. Cloud shadows are
independent of shadow maps, fade out in a full storm, and weaken with the atmosphere's blend weight, so a
cubemap-only background casts none. Ray traced reflections are not shaded by clouds.

`Strike(ground, seed)` starts a fork lightning bolt at a sky-frame ground point below the cloud base. The bolt is
procedural (the same seed always grows the same bolt): it starts high in the cloud, wanders through it, then branches
down to the ground point. Its leader grows in a few tens of milliseconds, the return stroke flashes and holds at full
brightness for 60 ms, the bolt may restrike once or twice, then it fades and thins over about half a second. The cloud glows from inside around the bolt.
Strikes follow `ProceduralSkySettings.LightningTime`, a real-time clock that the caller advances. The sky does not
darken the scene: `Dazzle(window, lightning_time, away_scale)` (0 to 1) says how strongly the strikes dazzle the
window's camera, full while any part of a bolt is in view and fading to `away_scale` times as much when the bolt is
well outside it. The caller lowers `ProceduralSkySettings.Exposure` (which scales the sky's natural light but not the
bolt or its glow) and its own scene lighting by it, so for a few frames only the bolt and the lit clouds are visible.
The sky adds no lights either: `GroundLights(lightning_time)` gives the ground point and flash brightness of each
strike whose return strokes are flashing, for callers that place a brief bright point light where the bolt hits.
`LightningVisible(lightning_time)` is true while any strike shows, from the start of its leader to the end of its fade, for callers
that avoid capturing lightning into slowly updated views such as reflection probes.

The sky does **not** generate a reflection cube map. Set `window.EnvironmentMap = null` when switching from an
authored environment to this sky unless a separate reflection source is intended. The C ABI exposes
`View3D_ObjectCreateProceduralSky`, `View3D_ObjectUpdateProceduralSky`, `View3D_ObjectBlendProceduralSky`,
`View3D_ObjectProceduralSkyStrike`, `View3D_ObjectProceduralSkyDazzle`, `View3D_ObjectProceduralSkyGroundLights` and
`View3D_ObjectProceduralSkyLightningVisible`;
destruction uses `View3D_ObjectDelete`.

### Rain

`View3d.Rain` owns rain that fills all of space around whichever camera draws it, so the density never drops however
fast the camera moves. Drops live in four nested layers of repeating tiles (8, 24, 72 and 216 units), each drawn in a
shell around the camera, so near drops are fine and close while far drops are sparse and merge into a haze about 100
units away. Each drop is drawn as a thin streak along its motion relative to the camera (`FallVelocity + Wind -
CameraVelocity`) over `StreakTime`, so moving the camera leans the streaks.

```csharp
using var rain = new View3d.Rain("Rain", View3d.RainSettings.Default);
window.AddObject(rain.Object);

// Each frame
var settings = View3d.RainSettings.Default;
settings.Intensity = 0.7f;              // 0 = none, small = light sparse shower, 1 = heavy downpour
settings.CameraVelocity = camera_velocity;
settings.Colour = sky_ambient;          // the caller lights the rain
settings.Time = game_time;              // drops move by the change in time, so slow time gives slow-motion rain
rain.Update(settings);
```

Rain draws after opaque geometry with premultiplied alpha. It has no fog, no shelter under roofs, and the C ABI is
`View3D_ObjectCreateRain` and `View3D_ObjectUpdateRain`; destruction uses `View3D_ObjectDelete`.

## Game systems

The procedural sky above, `View3d.Ocean` and `View3d.Atmosphere` wrap native game-agnostic systems from the Rylogic `game-systems` library
(`pr/game-systems/...`), which is linked into `view3d-12.dll` and exposed through its C ABI.

`View3d.Atmosphere` is a terrain-following GPU air solver with GPU tracers. `Atmosphere.Create(device, options, shader_cache_dir)` runs it on the
caller's D3D12 device with its own compute queue; it does not use the renderer. The creating thread owns the atmosphere and must make every later call.
Failures throw `View3d.AtmosphereException`. `Atmosphere.PrecompileShaders` fills a shader cache so later creation does not compile kernels.

## Populations (GPU-driven instancing)

`View3d.Population` draws many placements of one `View3d.PopulationPrototype` (up to 8 LODs, most detailed first). Each frame, for each
consuming view (the main camera and each shadow view), the GPU tests the instances, selects their LODs, and draws each (LOD, nugget) pair with
one indirect draw. The CPU work per frame does not depend on the instance count. The shader contract, including the rules for custom population
shaders and GPU producers, is in `pr/view3d-12/shaders/population.hlsli`.

```csharp
using var prototype = new View3d.PopulationPrototype(new[]
{
	new View3d.PopulationLod(detailed, min_size: 24, transition: 0.4f), // Projected radius in pixels
	new View3d.PopulationLod(simple, min_size: 6, transition: 0.4f),
	new View3d.PopulationLod(impostor, min_size: 1.5f),
}, draw_distance: 250);
using var population = new View3d.Population(prototype, instance_capacity: 65536, block_capacity: 1024);
population.InstancesUpdate(0, instances);                        // Slots [0, instances.Length)
population.BlockSet(0, bbox, first: 0, capacity: 64, live_count: 64); // Draws slots [first, first + live_count)
window.AddPopulation(population);
```

- **Ownership**: the LOD objects supply models only and are not added to a window. The prototype keeps its own reference to the LOD models,
  populations keep their prototype, and windows keep the populations they show, so `RemovePopulation` stops drawing and disposal order is free.
  Capacities are fixed at creation, and the caller chooses them; out-of-range blocks, slots, and payload ranges are rejected.
- **Blocks**: the CPU tests each active block's bounds against each view. The bounds must contain the bounding spheres of the block's live
  instances. Live instances of a block are contiguous, so changing a live count thins or grows a block without moving instances.
- **Fade bands**: `fade_in` and `fade_out` are camera distance bands, measured to each instance origin, in which instances fade with a dither.
  Two prototypes with an equal fade-out and fade-in band hand instances over (for example, near models to far impostors) without gaps or
  double coverage. When either band is used, the instance origin must lie inside the LOD model bounds.
- **Producers**: `Produce` queues a caller compute shader that writes instances, live counts, and payload on the GPU before the next frame's
  classification. The caller still declares the block bounds on the CPU. Live counts above a block's capacity are clamped and reported.
- **Procedural vertex shaders**: a LOD object created with the `ProceduralVertexId` vertex source can generate or deform its vertices with
  procedural ForwardRender and ShadowMap vertex shaders that place each vertex at its instance (see `population.hlsli`). The model bounds and
  block bounds must contain the deformed vertices. Shadow views that contain such a population re-render every frame, because procedural
  constant changes are not visible to the shadow cache.
- **Shadows**: populations cast shadows, except from LOD nuggets with the `ShadowCastExclude` nugget flag. A population whose LOD nuggets all
  exclude shadow casting is not a shadow caster, and its procedural LODs need no ShadowMap vertex shader.
- **Diagnostics**: `Stats()` returns `PopulationStats` without waiting for the GPU. The CPU fields (capacities, active blocks, resident,
  scratch, and uploaded bytes, producer dispatches) are current. The classification counters (blocks rejected and overflowing, instances
  tested, entries per LOD, indirect draws, live-count violations) are the latest the GPU has completed, so they lag the displayed frame by
  the frames in flight, and are summed over every view that has drawn the population. A view that stops drawing keeps its last counters.
  An instance in a LOD transition writes an entry in both LOD lists, so entries can exceed visible instances.

The `population_field` demo in `view3d-12-tests` (`--interactive --demo population_field`) shows a deterministic 65536-instance field with
its diagnostics. It is a measurement fixture only; performance budgets for populations have not been set.

## Rylogic.Gfx.UI (View3DUI managed API)

`Rylogic.Gfx.UI` is a WPF-free managed wrapper over the native `view3d-ui.dll`. It exposes copyable, value-typed
descriptors identified by stable `ControlId`/`ResourceId`/`StyleId`/`TemplateId` handles instead of a managed UI
element identity contract; there are no per-frame managed callbacks.

- **Ownership**: `UiRuntime` loads `view3d-ui.dll`, validates that every native ABI struct size matches its managed
  mirror (see `Native.cs`/`Types.cs`), and creates `UiContext` instances via `CreateContext(config, device, window)`.
  `UiRuntime` and `UiContext` are both `IDisposable`; disposing a runtime does not require its contexts to already be
  disposed, but a context must not outlive the runtime that created it.
- **Threading**: `UiRuntime` and the contexts it creates are affine to the OS thread that constructed the runtime.
  `CreateContext` and `Dispose` (and all `UiContext` operations) throw `InvalidOperationException` if called from any
  other thread - this mirrors the native library's own single-threaded contract and is enforced entirely in managed
  code before any native call is made.
- **Revisions**: all tree mutation goes through `UiTransactionBuilder`, which batches upserts/removes/reorders and
  resource/style/template additions/removals into a single native call via `Apply(context, base_revision, revision)`.
  `base_revision` must equal the context's currently accepted revision and `revision` must be exactly
  `base_revision + 1`; otherwise the native library rejects the whole transaction atomically (`EStatus.StaleRevision`
  or `EStatus.InvalidArgument`, surfaced as a `View3dUiException`) and the accepted revision is left unchanged.
- **Event draining**: `UiContext.DrainEvents()` (or the `Span<UiEvent>` overload for a caller-owned buffer) removes and
  returns all pending `UiEvent` records since the last drain, each carrying the originating `ControlId`, `EEventKind`,
  the revision/sequence/edit-generation it was raised against, a decoded payload string, and an optional typed numeric payload.
- **Semantics**: `UiContext.CaptureSemantics()` (or its `Span<UiSemanticNode>` overload) returns a flattened snapshot of
  the accessible-semantics tree as of the most recent `Update(ViewportState)` call - call `Update` at least once after
  applying a transaction before capturing semantics that should reflect it.
- **Diagnostics**: `UiContext.GetDiagnostics()` returns native `UiDiagnostics` counters (accepted revision, control
  count, rejected-transaction attempts, etc.) for direct inspection; native status codes are always surfaced as a
  `View3dUiException` carrying the originating `EStatus`, never swallowed.

### Visibility

`UiControlDesc.Visibility` uses `EVisibility.Visible` (default), `Hidden`, or `Collapsed`. Visible controls draw, accept input, and occupy layout space.
Hidden suppresses the whole subtree's drawing/input but retains its allocation. Collapsed removes the subtree's layout extent, margins, padding, and stack spacing.
Changing an ancestor's visibility also affects descendant input and semantics. An unavailable subtree loses focus, pressed/captured interaction, and composition;
call `Update` after submitting the transaction to refresh layout and semantic snapshots.

The current native ABI is version `0x000B0000` / struct version `11`; use matching managed and native binaries. Replace the old boolean `Visible` property with `Visibility`:
`true` becomes `EVisibility.Visible`, and `false` becomes `EVisibility.Hidden` to preserve behavior. Select `Collapsed` explicitly to remove space.
No auto-sizing or clipping behavior is implied.

### ProgressBar

`UiControlDesc.Type = EControlType.ProgressBar` is a horizontal, retained, read-only progress indicator. `Value` is finite normalized completion in `[0, 1]`
(default `0`), including while `IsIndeterminate` is true. `IsIndeterminate` defaults to false; true displays activity without implying a percentage.
Update the descriptor through the usual transaction path when completion or mode changes. Set `StyleVisual`'s `foreground` constructor argument
(`m_foreground`) for the indicator and `fill` (`m_fill`) for the track. Border, corner radius, opacity, and foreground state transitions use the normal style path.
Custom styles must specify their indicator colour; the built-in default style supplies a blue indicator. Explicit layout width/height are required as for other controls.

Activity is a quarter-width indicator travelling smoothly back and forth within the track every 1200 ms, driven entirely by `ViewportState.m_time_ms`.
Hosts must keep supplying finite time and updating/rendering frames; no new transaction, event, managed animation callback, or percentage update is needed.
Hidden/Collapsed ancestors suppress its drawing normally. It is hit-test transparent and does not block host input; modal input ownership belongs to the host.
Put any visible label in a separate Text control. `Name` and `Description` supply accessible labeling.

Semantics expose `Role = EControlType.ProgressBar`, `ProgressValue`, and `IsIndeterminate`, plus percentage `Value` text only in determinate mode.
UI Automation exposes ProgressBar control type and a read-only RangeValue pattern with minimum 0 and maximum 1 only while determinate.
Activity animation does not change accessible completion or emit input events. Templates may supply `Background`, `Track`, `Indicator`, and `Ticks` role parts.
ABI 6 extends ControlDesc, Event, and SemanticNode beyond the earlier progress/style fields; rebuild native UI clients and refresh the managed wrapper and native runtime together.

### Slider

`UiControlDesc.Type = EControlType.Slider` is a reusable finite scalar, horizontal by default; set `UiControlDesc.Orientation = EOrientation.Vertical` for a vertical slider (minimum at the bottom). Set finite `Minimum`, `Maximum`, `Value`, and `Step`; defaults are `0`, `1`,
`0`, and `0.1`. Maximum must be greater than Minimum, Value must lie in the inclusive range, and Step must be positive and no larger than the range.
Native and JSON descriptor validation reject invalid values atomically and never clamp caller data.

The accepted descriptor remains authoritative. Click-to-position, captured drag, Left/Down, Right/Up, Home/End, and accessibility SetValue produce
`EEventKind.ValueChangeProposed`. `UiEvent.HasNumericValue` is true and `UiEvent.ProposedValue` exposes the typed `double` proposal without parsing text or depending
on culture. The proposal retains normal accepted-revision and event-sequence ordering and coalesces per slider. Apply the accepted/normalized value in a later
transaction; until then visuals and semantics continue to report the previous `UiControlDesc.Value`.

The built-in template draws a track and thumb. Style `fill` paints the track, `foreground` paints the accepted-range indicator, and `thumb` paints the thumb. Slider uses
the normal layout/DPI, focus traversal, hover/pressed/focused/disabled channels, pointer capture, and visibility model. Disabled sliders emit no proposals.
`UiSemanticNode` reports `Role = EControlType.Slider`, accepted `RangeValue`, `RangeMinimum`, `RangeMaximum`, `RangeStep`, and SetValue/Focus actions.
UI Automation exposes Slider with RangeValue; disabled state makes it read-only.

### JSON documents (`Rylogic.Gfx.UI.Json`)

`Json.UiDocument.Parse(string json)` is a managed-only conversion layer - the native library never parses JSON. It
walks a `System.Text.Json` document tree and produces the exact same typed descriptors
(`UiControlDesc`/`UiResourceDesc`/`UiStyleDesc`/`UiTemplateDesc`) that runtime code builds directly, so
`UiDocument.ToTransactionBuilder()` produces a `UiTransactionBuilder` equivalent to one built by hand. Only the closed
initial control/layout/style/template/resource/event/semantic vocabulary is accepted; there is no arbitrary drawing or
control registration. Every malformed document, unknown enum name, dangling id reference (style/template/font
resource), duplicate id, zero control id, or oversized template part list is rejected with a `UiJsonException` naming
the offending JSON path (e.g. `$.tree[0].style_id`) before any native call would ever be attempted.
`UiDocument.Serialize()` writes a deterministic canonical form with stable collection/property order and explicit values,
so equivalent documents converge to byte-identical JSON.

Schema version `3` represents visibility as `"visibility": "Visible"`, `"Hidden"`, or `"Collapsed"` and defaults to Visible when omitted.
Earlier schema versions and the old `"visible"` boolean are rejected, not automatically converted.
ProgressBar adds optional `"value": 0.25`, `"is_indeterminate": true`, and style visual `"foreground": "#00FF00FF"` properties within schema 3;
no existing property changes meaning. Canonical serialization writes these fields explicitly.
Slider adds optional `"minimum"`, `"maximum"`, and `"step"` alongside `"value"`, and style visual `"thumb"`, within schema 3; canonical serialization writes them explicitly.

### Templates and image skins

`UiTemplateDesc.AddPart(UiTemplatePart part)` adds a role part: `ETemplatePart.Background`, `Track`, `Indicator`, `Thumb`, `Ticks`, or `Text`. Each part has an
optional `StyleId` (none uses the control's style), margins inset from the control's content box, an optional `Width`/`Height`, and `TickParams` for `Ticks` parts.
Native validation rejects roles that do not apply to the template's control type and repeated roles (only `Ticks` may repeat).

`UiResourceDesc.Image(id, texture, name)` registers an `EResourceKind.Image` resource from a `View3d.Texture`; the texture's owner must keep it alive while the
resource is registered. `StyleVisual`'s `image` argument takes an `ImageBrush` that draws a (optionally nine-sliced, tinted) source rectangle of that image over the
style's box. `ImageBrush.None` draws no image.

Schema version `3` adds these to JSON. A resource of kind `"Image"` names its texture with a caller key, `"texture": "hud_atlas"`, because JSON cannot hold texture
handles; `UiDocument.TextureKeys` lists the keys and `ToTransactionBuilder(key => texture)` resolves them (an unresolved key throws `UiJsonException`).
Style visuals accept `"image": { "image_id", "source": { "x", "y", "w", "h" }, "slice_left", "slice_top", "slice_right", "slice_bottom", "slice_scale", "tint" }`
(tint defaults to white). Template parts are `{ "role", "style_id", "margin_left", "margin_top", "margin_right", "margin_bottom", "width", "height", "ticks": { "interval",
"major_every", "major_length", "minor_length", "thickness", "align", "label_font_id", "label_decimals", "label_gap" } }`. Controls accept `"orientation": "Horizontal"`
(default) or `"Vertical"`, and `"text_align": "Left"` (default), `"Center"`, or `"Right"`, which places a `Text` control's text and is ignored by other control types.
Schema version `2` and the old named template parts (`"name"`, `"primitive"`, `"required"`) are rejected.
