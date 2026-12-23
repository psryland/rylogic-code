# Physics sandbox

## Conventional rigid-joint ragdolls

`scenes\rigid_ragdoll_dispersed.json` and `scenes\rigid_ragdoll_pile.json` explicitly use `scene.rigid_ragdolls`.
Their demo commands are `rigid-ragdoll-dispersed` and `rigid-ragdoll-pile`, distinct from retained articulation demos.
Each has 100 ten-link ragdolls: 1,000 dynamic rigid bodies, 900 physical connections and 1,800 D6 constraint records,
plus a static ground body. The authored settings are three substeps, ten velocity iterations and one position iteration.
This is a conventional rigid-joint approximation, **not reduced-coordinate articulation throughput**. `scene.articulations`
retains its existing reduced-coordinate meaning and implementation; no environment switch changes either model.

The conventional authoring domain is floating-root trees with unique, parent-before-child link names, centred collision
shapes, shape-derived positive mass/density, and finite initial frames/motion. The collection currently supports ragdolls
with optional ground, not mixtures with ordinary bodies, separate constraints, reduced-coordinate trees, water, terrain
or atmosphere. Connections are positive-X hinges (`serial` with one revolute axis) or `spherical` three-axis connections.
Hinges retain their initial angle/rate; spherical connections retain their initial unit quaternion and child-joint-frame
angular velocity. Root velocity is expressed in root coordinates. Child origin motion includes both parent motion and the
offset of the authored child joint frame. Shape offsets, off-centre mass and explicit inertia overrides are not supported
by this authoring boundary.

Each connection uses separate hard anchor/limit rows and angular-only drive rows. Spherical `swing_x`, `twist` and `swing_z`
limits become independent D6 rotation-vector bounds; they do not reproduce an elliptical swing/twist limit law.
Finite positive damping is required. The child-first actuator receives a negative row impulse, so target velocity
`-torque/damping` gives child torque `torque - damping*relative_speed`. Torque retains the authored child mass, period,
phase and per-axis golden-angle phase offset. The native C ABI and managed matrix-authored D6 endpoint APIs remain unchanged.

Rendered conventional scenes automatically use the existing Population renderer at full coverage and one full-detail LOD.
This adapter accepts **opaque, awake, never-sleeping dynamic boxes/spheres**, followed by optional ground. Each body must
have one shared unposed model, with no child graphics or per-instance material override. Unsupported presentation inputs
fail explicitly rather than disappearing or switching to a second rendering path. Other scene types retain their ordinary
presentation. No bodies, physical contacts or solver iterations are removed by batching.

## Rendered clock diagnostics

Launch with `-profile` to enable the existing profile log. Ordinary scene construction writes no mandatory evidence file.
An enabled report adds `rigid_ragdoll_profile,dynamic_bodies,physical_joints,constraint_records` after scene loading.
Runtime rows preserve the original 47 columns and append `steady_time_s` and `discarded_simulation_s`, each to nine decimals.
The former exposes the existing in-process last-render steady-clock sample, not a calendar timestamp.
The latter counts scaled elapsed-time clamping and actual excess-whole-tick backlog removal; neither scheduling policy changes.

For rows 5 through 35, use the difference between their steady samples and sum steps/renders/discard over rows 6 through 35.
Those clock differences include report-publication time; summing the profiler's reset-rebased report durations does not.
Completed scene time, submitted pending ticks, fractional accumulator phase and render/callback phase have different boundaries.
Their endpoint residual is not automatically discarded simulation. Recorder load and renderer-free runs do not establish rendered FPS.

GPU prepare/execute/reset phase totals include early substep flushes as well as the final submission and completion.
The existing flush policy is unchanged; host GPU-wait time is an availability measurement, not a shader-execution timestamp.

## Focused native tests

Build the normal owning project in Debug with `/p:RunUnitTests=false /p:RylogicGeneratePackageOnBuild=false`.
The shared native runner retains unqualified class-pattern filters and also accepts exact `Class.Method` selectors
(including for `-exclude:`). Use the full class name printed by the runner, including namespace and `TestClass_` prefix:

```text
unittests.exe pr::unittests::TestClass_UnitTestSelectorTests.QualifiedMethodsAndUnqualifiedClasses -asserts:stderr -verbose
physics-sandbox.exe -unittests RigidRagdollAuthoringTests RigidRagdollDriveTests
```

Qualified selectors do not use substring or wildcard matching. Check that the selected methods actually ran and passed;
zero selected methods do not establish success. The sandbox writes console output through `CONOUT$`; set `PR_UNITTEST_LOG`
to retain its test report, and `PR_ASSERTS_TO_STDERR=1` for unattended execution. Per-method results also appear in the normal
`obj\unittests\<runner>\timings.csv` report.

## Details panel

The details panel starts hidden and does no value formatting while hidden. Use **View -> Details panel**, or press **D** with the viewport focused,
to show or hide it. The menu checkmark reflects visibility; the pin button also hides it. While paused, opening the panel or changing scene data
refreshes its values once. An unchanged paused scene
does not repeatedly rebuild the text. Stepping, loading/resetting a scene and changing the sleeping policy request a refresh.
During continuous playback, values remain deferred until pause, as before. Refreshed text preserves the current scroll position.

## Repeatable physics comparisons

Use `-scenediag -scene <scene.json> -steps 600 -report 1 -engine_profile -quiet` for per-step,
renderer-free Debug profiles. Preserve each scene's settings: `brick_wall_2000.json` uses one
substep and includes the wrecking-ball impact; `generated_stress.json` contains 620 boxes and
380 spheres, with falling bodies and later ground contact. Compare matching simulation-step
ranges, including contact buildup, rather than only the initial sparse steps.

Profile rows include `rigid_state_hash`, a deterministic fingerprint of rigid-body transforms,
world velocities and sleep flags in scene order at the reporting boundary. Hashing is outside
the timed physics step. It excludes articulation state and hidden solver caches, so a matching
hash is not a complete engine-state equivalence proof. Repeat the unchanged baseline first:
GPU execution and contact ordering can already produce different trajectories between runs.
Use the same reporting cadence in both arms and record GPU clocks; untimed diagnostics can
still affect pacing and the GPU power state. Renderer-free timings do not establish rendered FPS.

Profile rows also include `dynamic` and `sleeping` (rigid-body counts at the reporting boundary), `pairs` (collision pairs in the last step), and
`terrain_units_tested` and `terrain_units_culled` (terrain cull units per step, summed over its substeps and averaged over the report interval). Per-stage host
columns such as `sleepwake_ms` and `collide_ms` are recorded only when the physics library is built with `/p:PhysicsProfile=true`; otherwise they read 0.

## Sampled terrain stress demo

Choose **Demos -> Stress and Scaling -> Sampled Terrain (1,000 Bodies)**, or load
`scenes\terrain_samples_1000.json` (`terrain-samples-1000` catalogue command). It deterministically
spawns 200 each of boxes, spheres, capsules, octahedral polytopes and triangles, all 1 kg,
in 25 separated rows of 40 objects over a 30 x 18 m footprint at heights 5-6 m.
Outer dimensions are at most about 0.7 m. Gravity is -9.81 Z, elasticity 0.05, friction 0.3,
with four internal substeps and capacity for 65,536 collision pairs/contacts.

This demo uses the **0.16 m surface-spacing default** for terrain. The surface overlay shows the terrain spacing in terrain scenes and the buoyancy
spacing in water scenes (see *Display sampling*); it remains a
geometry display rather than a list of active contacts. All feature points are retained by the shared plan builder, not decimated.

| Primitive (200 each) | Samples/body at 0.1 m | Samples/body at 0.16 m |
| --- | ---: | ---: |
| Box | 294 | 150 |
| Sphere | 486 | 216 |
| Capsule | 230 | 125 |
| Octahedral polytope | 880 | 464 |
| Triangle | 182 | 90 |
| **Total for 1,000 bodies** | **414,400** | **209,000 (50.43%)** |

Counts are actual shared-plan populations; there is no per-query execution counter.
The area-density estimate `0.1*sqrt(2)` gives 230,000 samples here, so quantized subdivisions
and feature contributions require a slightly larger spacing to approach half the original count.

A bounded Release A-B-B-A comparison on an RTX 3080 Ti (600 frames/run, four substeps,
first 120 frames excluded) measured median warmed interval means of **4.20 -> 2.03 ms**
for terrain GPU work and **26.14 -> 23.79 ms** for whole physics. These are headless timings,
not interactive FPS. Final report-boundary penetration on the independent 0.05 m references
rose from **5.4-5.9 mm to 10.4-10.9 mm**; all runs retained 1,000 finite bodies with downhill
movement and no capacity failure. Neither this reference grid nor report cadence proves a
global worst-case penetration bound. The reduced-density terrain demo was visually approved.

The asset-free terrain has 4 m regional wavelength and 1.6 m amplitude, with the other spatial
bands disabled and the fixed family datum offset near zero. Its many slopes and hollows allow
spheres/capsules to roll and other shapes to slide/tumble. There is no artificial settling
damping, rolling resistance, water or hidden ground collider. The render mesh uses the same
canonical recipe/height/normal as collision but is only a visual approximation.

The existing `scene.terrain` block now installs physical terrain as well as its preview.
The optional `surface_finest_detail`, `surface_min_spacing` and `surface_max_spacing` keys set the terrain collision `surface::SamplePolicy`.
They default to a flat counterpart and a fixed spacing of the shared **0.16 m**. An explicit scene override affects
terrain collision (and the surface overlay in scenes without water), not buoyancy. The water `forces` block accepts the same three keys for buoyancy.
Optional `recipe` settings are `sea_level_bias`, `uplift_height`, `mountain_base_height`,
`supported_coordinate_abs`, and the bands `regional_base`, `region_selector`, `region_uplift`,
`plains`, `hills`, `mountains`, `domain_warp`. Bands accept `amplitude`, `wavelength`, `octaves`,
`lacunarity`, `persistence`; mountains also accept `roundness`, `weight_gain`. Domain-warp amplitude
is measured in metres. The complete demo JSON is a reproducible example.
Invalid recipes/spacing fail scene loading. See `include\pr\physics\terrain\landscape\README.md`
for coverage, manifold/resource limits, ownership and discrete/substep limitations.

For a renderer-free bounded run:

```text
physics-sandbox.exe -scenediag -scene projects\tests\physics-sandbox\scenes\terrain_samples_1000.json -steps 600 -report 60 -engine_profile
```

`terrain_metric` rows measure retained dynamic bodies, sleeping/downhill counts, displacement,
height drop, finite state, mechanical energy and maximum normal penetration on an independent
0.05 m surface reference grid using CPU FP64 terrain queries. These checks happen at report
boundaries, not continuously, and are excluded from timed physics steps. Profile CSV adds
`terrain_gpu_ms` and `water_gpu_ms` (GPU timestamps across all substeps); other timings remain host durations.
Omit `-scan` for timing because contact-event collection has a significant independent cost.
Headless physics rate does not measure interactive/rendered FPS. Sample overlays start off.
Capsule surface points/normals are supported; see below.
The diagnostic's CPU penetration measurement expands compound shapes into leaf pairs because the CPU narrow phase has no array pairs.

## Felled forest stress demo

For an isolated rolling-contact check, load `scenes\cylinder_rim_and_side.json`. Both cylinders have the same shape and material. The green one starts
with its centre of mass beyond its base and should topple; the blue one should roll along the ground and then stop. Spin resistance is zero.

Choose **Demos -> Stress and Scaling -> Felled Forest (1,000 Trees)**, or load `scenes\felled_forest_1000.json` (`felled-forest-1000` catalogue command).
It reproduces Petri felling every tree within 125 m at once. 1000 dynamic trees stand upright on their stumps and fall away from the centre, with
an initial velocity and spin equal to Petri's push (an impulse of 0.5 m/s of the body's mass at two thirds of the tree's height). An explosion 30 m below
the centre also throws every tree up and outward at its centre of mass, at 10 m/s at the centre falling to 3 m/s at the edge, so inner trees run into
outer ones. Each tree is Petri's exact
felled body, 17.6 to 96.3 m tall: a flat butt cylinder, the trunk capsules above the 0.4 m stump cut and the inner half of every thick branch, about
11 shapes per tree, density 700. The bodies use 48 shapes from four species, each prototype at three heights. Every felled tree leaves a static
eight-sided stump prism. 817 static standing trunk prisms (Petri's tree colliders), at the same tree density, fill a 45 m ring around the felled disc,
so the outermost trees land on them. The trees fall onto each other, onto stumps and onto the standing trunks. The terrain is nearly flat
(0.25 m amplitude, 30 m wavelength). Friction 0.8, rolling resistance 0.4, restitution 0.05, two substeps and capacity for 262,144 collision pairs match
the game. Settled trees sleep here, whereas the game makes settled trees static bodies.

The scene is generated from Petri.World by a script outside this repository; do not edit it by hand.

```text
physics-sandbox.exe -scenediag -scene projects\tests\physics-sandbox\scenes\felled_forest_1000.json -steps 900 -report 60 -engine_profile -no_terrain_metric
```

To check settling rather than timing, run the unchanged scene to 80 simulated seconds:

```text
physics-sandbox.exe -scenediag -scene projects\tests\physics-sandbox\scenes\felled_forest_1000.json -steps 4800 -report 1200 -sleep_metric -no_terrain_metric
```

The sleep check fails if any dynamic tree is still awake at the end. A passing count does not measure overlap: sleeping pairs are normally omitted from
collision detection. To check penetration independently, sample the final poses with the bodies awake and without gravity, velocity or position correction.

`-no_terrain_metric` skips the `terrain_metric` rows. Their CPU reference-grid sampling covers every dynamic surface, which takes minutes per report for
these trees. `-fused_colour_sweep_limit N` overrides `EngineConfig::fused_colour_sweep_limit`, the largest contact set that the resolver sweeps with
one thread group instead of one dispatch per colour.

## Compound shapes

Scene JSON shapes may use `"type": "compound"` with a `"children"` array. Each child is an inline primitive shape object (not a compound)
with optional `"position"` and `"rotation"` (degrees) giving its placement in body space. Mass and inertia are derived from the children,
so overlapping children count their shared volume twice. `scenes\floater.json` includes a box/sphere/capsule/polytope compound floater.
For `"line"` shapes, `"thickness"` is the capsule radius.
`"cylinder"` shapes are flat-ended solid cylinders along body Z, with full `"length"` between the caps and side `"radius"`.

**Buoyancy > Wooden Cart** (`-demo wooden-cart`) releases a timber chassis and two independently hinged wheels into calm water.
The narrow drawbar overlaps the underside of the deck. The cart should dip, resurface and settle upright. To trace the chassis for four seconds:

```powershell
physics-sandbox.exe -scenediag -demo wooden-cart -steps 240 -dt 0.016666666666666666 -body 0 -trace_start 1 -trace_end 240 -quiet
```

## Rigid-body display

Thick lines are rendered as capsules with a cylindrical segment and hemispherical ends. The renderer reuses one exact mesh for each distinct
length/radius pair, rather than stretching a unit capsule: a 2 m segment with a 0.1 m radius extends 1.1 m from its centre in either axial
direction. Boxes, spheres and zero-radius lines still use shared meshes scaled per instance. Graphics do not change collision geometry.

## Sample overlays

The **View → Overlays and diagnostics** submenu has two independent checked options:

- **Surface samples + normals**: amber sample points and green outward-normal segments, 0.1 scene units long.
- **Sleeping-body transparency**: the existing reduced-opacity sleep diagnostic, enabled by default. Turning it off restores the ordinary body colour/opacity
  regardless of sleep state. It applies to rigid bodies and articulation links, preserves contact-priority colours, and never changes or wakes physics state.

Both options work together with either **View → Normal** or **View → Contact Priority**, and retain their selections across scene reload/reset.
The sample overlay starts disabled and includes sleeping dynamic rigid bodies and movable articulation links.
Static bodies/ground, fixed-world articulation chains and shapeless links are excluded. A fixed joint below a movable joint is included.
No buoyancy registration, water or submerged state is required. The **B** key retains its separate buoyancy wetness/culling/force diagnostic.

## Display sampling

This is a geometry visualization, not a new physics sampling policy.

- Surface geometry comes from `physics::surface::BuildPlan` and `EmitSurfaceSample` with the sample policy of the physics the scene exercises:
  the scene's `WaterConfig::m_surface` (default fixed `buoyancy::DefaultSurfaceSpacing`) when it has water, otherwise the terrain's
  policy when it has terrain, otherwise the shared fixed `surface::DefaultSpacing`. Each body's request comes from the size of its whole shape.
  Buoyancy's per-hull minimum sample count (`buoyancy::BuildHullSurfacePlans`) is not applied, so small hulls may show fewer points than buoyancy uses.
  See `include/pr/physics/surface/README.md` for its feature, area-weight and coverage contracts. Every surviving sample is drawn; there is no display decimation.
  Corners/edges retain separate face-normal segments, rather than a single averaged normal.
- The spacing is chosen at scene load, so the overlay does not follow later changes to a live buoyancy configuration.
- Compound children already store shape-to-root transforms. These are applied once during geometry creation; rigid-body or link root-to-world transforms
  are applied by persistent renderer instances. The array's transform is not applied again.
- Existing compound ownership rules remove enclosed/overlapped surface contributions. These are geometry ownership
  tests, not wetness filters. The display inherits their finite epsilon and coincident-boundary behavior.

Surface display supports boxes, spheres, capsules/thin lines, triangles, convex polytopes and nested arrays of those primitives.
Every leaf's shape-to-root transform is applied once. Capsules show their true outward normals; zero-area points/segments show positions without invented normal lines.
Surface ownership includes capsule containment, so enclosed sibling surfaces are not displayed.
Unsupported geometry, invalid plans, allocation failures or unrepresentable renderer buffers are reported
in the status bar with the affected target count, overlay type and first reason. An affected overlay is not partially displayed within a hull,
and failed unchanged overlays are not retried every frame.
Very large valid shapes may take time and memory to visualize; this is not a throughput promise.

## Cache and renderer ownership

The scene owns one immutable model per collision-shape pointer and separate persistent instances per target. CPU sample vectors are discarded after upload.
Steady frames only select targets, look up cached objects and update transforms; sampling/model construction happens on first use or after invalidation.
The overlay option and spacing invalidate the cache when changed. Scene replacement clears it before releasing shapes; `Body::Shape` changes mark it stale.
Direct mutation of otherwise immutable shape storage must also call `m_sample_overlays.Invalidate()`.

The UI completes GPU work and clears draw lists before reset/load/test-scenario replacement or destruction. Deferred overlay invalidation is consumed after
clearing the previous draw lists and waiting for the GPU. Instances are not retired when bodies sleep or move offscreen.
Overlays disable depth testing/writing and explicitly use the post-alpha sort group so opaque geometry does not hide interior points.

For a shape with `S` emitted samples and `K` convex children, first-use ownership filtering performs at most `O(S*K)` containment queries, plus each query's
primitive cost. Surface-plan setup is inherited from the shared sampler.
Uploaded geometry and transient generation storage are `O(S)`. Steady-frame overlay work is expected `O(number of targets)` hash lookup/transform work,
excluding rendering; articulation mobility is cached at scene construction.

## Validation and manual check

The sandbox owns `SampleOverlayTests`, `SampleOverlayMenuTests` and `SceneSampleOverlayTests`; select them with
`physics-sandbox.exe -unittests SampleOverlayTests SampleOverlayMenuTests SceneSampleOverlayTests`.
They cover menu independence, sleeping/static selection, articulation mobility, compound transforms and incident normals, ownership,
surface-only polytopes, deterministic output, real renderer model sharing and reset/shape invalidation.
Sleeping-transparency tests also check its enabled default, option independence, preserved RGB/source opacity and unchanged sleeping/force state.
An actual off-screen GPU readback checks surface points and normals inside an opaque occluder. Its paired negative cases deliberately
select the pre-opaque sort group and verify the same geometry is hidden, proving draw order rather than merely inspecting depth flags.
Capsule tests also check shared-emitter parity, nested transforms, surface-union ownership, thin-line points-only rendering
and cached surface models for nested arrays.

Paul should visually check the sample overlay in a mixed/compound scene, with each base view mode and a sleeping body.
Check that normals point outward, points remain visible through the regular object rendering, and resetting or loading a scene with the overlay
enabled updates the clouds without leaving old objects. No automated screenshot or interactive-app driving is required.
Toggle **Sleeping-body transparency** off/on with sleeping rigid bodies and articulation links; verify their ordinary appearance is restored without waking them.
