# Baseline terrain evaluator

`BaselineSurface` prepares a bounded immutable recipe on the CPU. Ordinary CPU
queries, compute shaders, and vertex shaders use the same terrain composition,
noise hash, interpolation, analytic derivatives, and domain-warp Jacobian.
There is no GPU dispatch inside a CPU height query.

## CPU

### GPU engine collision consumer

`physics::Engine::Terrain(std::optional<BaselineSurface> surface, float spacing = surface::DefaultSpacing)` owns an
immutable copy of the source and compact shared surface plans. `std::nullopt` removes it. Call only
between completed frames; replacing/removing the source invalidates cached geometry and wakes
submitted dynamic bodies/trees on the next step. Caller-owned shape geometry remains immutable
until `ResetCaches()`. Terrain uses `surface::DefaultSpacing` (**0.16 m**) unless explicitly overridden. Buoyancy has
separate surface-spacing and volume-spacing defaults; see `include\pr\physics\surface\README.md`.

Every dynamic rigid body and moving articulation proxy retains its instance, including sleeping bodies.
Contact generation uses ordinary broadphase sleep eligibility: an awake body or a sleeping body in a
disturbed island is sampled, while unchanged sleeping support is skipped. Disturbed sleepers retain
their terrain support during impacts. Domain/bounds checks still precede rejection.
Boxes, spheres, thick/thin lines, triangles, convex polytopes and array leaves use the same
`surface::BuildPlan` / C++-HLSL emitter. Zero-area geometry has zero-weight segment/point coverage.
`NoShape` is a sentinel, not physical geometry. Each leaf's shape-to-root and body's root-to-world
transform is applied once; no buoyancy registration, wetness or union-ownership filtering applies.

For each eligible instance, the GPU streams every ordinal and queries `BaselineEvaluateLocal` at its world XY, using a recipe
prepared around the world origin over the surface's whole supported range. Sample positions are already single-precision world
coordinates, so this adds only single-precision lattice rounding (about 0.25 mm at 4 km), and contacts match a renderer that uses
the same evaluator. Construction throws `out_of_range` when the supported range is too large for the shortest wavelength (see
`LocalRecipe` below); the domain check and material still come from the double-precision recipe. A candidate within
1 mm of contact, or penetrating, retains the actual upward normal `n = normalize(-dx,-dy,1)`.
Its normal-distance depth is `(height - z)*n.z`, not vertical gap. This is distance to the local
tangent plane through the vertical terrain projection, not a closest-point search on curved terrain.
The existing solver receives the negative normal in body-A space, the midpoint
`sample + n*depth/2`, and an owned infinite-mass, shapeless world endpoint as body B.

Selection is deterministic in primitive ordinal order: up to eight slope groups, with normals
within 10 degrees of each group's first normal, and four world-XY quadrants per group. Each slot
retains its deepest sample; depths within 0.1 mm prefer a larger horizontal lever arm. Selected
normals are never averaged. Distinct sides of a hollow can therefore supply simultaneous constraints.
The existing local-point warm-start keys provide temporal reuse; selected points can still change.
This is a bounded manifold approximation, not a guarantee that every penetrating sample becomes
a solver constraint. More than eight slope groups fails explicitly rather than dropping a side.

A global upper-height bound permits a constant-time quick rejection of definitely-above primitive
bounds. It sums absolute octave amplitudes with an eight-times per-octave noise bound, the absolute
uplift/mountain offsets and the fixed 35 m hills offset; a factor-two margin covers the bounded
family blend and rounding. It is intentionally loose and is not a sampled maximum or centre query.
Domain/bounds validation precedes rejection. Nonfinite/unrepresentable queries, plans, resource
sizes, more than 65,535 convex instance groups and contact-buffer overflow reject the frame before
publishing CPU body state. Device allocation failures propagate. No sample-count cap silently
reduces coverage.

This is **discrete collision**, optionally using the engine's existing internal substeps. There is
no CCD, support refinement, terrain collision mesh or CPU transform clamp. Choose time steps so
translation/rotation during a substep are small relative to bodies and terrain features. Finite
spacing and existing solver slop permit small residual penetration; arbitrarily narrow terrain
features between samples are not guaranteed to be detected.

Plans rebuild with the shape cache and are generated only on first dynamic use; irrelevant static
geometry does not need a representable surface plan. Mass changes that make a shape dynamic prepare
its plan before participation. Per-frame instance streams carry only body/shape/child indices.
Leaves are grouped into batches that fit a fixed candidate budget. Each 64-thread group evaluates a
chunk of 64-sample blocks of one leaf (one block per chunk for the terrain), and each block
publishes a mask of its valid samples so the selection stage reads only stored candidates. Work is
linear in evaluated samples times evaluator cost and the bounded slope search.

Before terrain sampling, a cull pass tests one 32-sample cull unit (half a block, owning one mask
word) per thread. Each run of 32 plan ordinals has a shape-local box around its sample positions;
units smaller than blocks keep these boxes tight on thin, spread-out shapes such as branches. The
pass places the box in world space and compares its lowest
point with the terrain height at the box centre plus a proven slope bound times the box's horizontal
half size. Slope bounds come from `SurfaceBounds`, built on 4 m cells in 16 x 16 cell pages near
the current leaves (at most 16 new pages per upload). The comparison adds the leaf's speed bound
times the substep time and margins for single-precision evaluation. A unit that provably cannot
reach the terrain publishes an empty mask word, and only the surviving units are sampled, one
32-lane group each, through an indirect dispatch. A unit over unbuilt pages, or whose bounds are
not finite, is sampled. A leaf with more than 32,767 chunks would need more survivor groups than one
dispatch can launch, so it is sampled exhaustively in a batch of its own. The single-precision margins are fixed (0.02 m height, 0.1 gradient) and
cover recipes that the local evaluator reproduces within its validated gates (see below). An
ill-conditioned recipe has no fixed float error bound (see the precision contract), so culling may
then differ from exhaustive sampling, which is equally unreliable for it. For well-conditioned recipes, results
are bitwise identical to sampling every block (`TerrainBlockCullingTests` compares both over
hundreds of steps, including a fast-falling body). `EngineConfig::terrain_block_culling` (default
on) disables the cull. `Engine::StepProfile::m_terrain_cull_units_tested` and `m_terrain_cull_units_culled`
count the units tested and culled, summed over the step's substeps; both are 0 with culling off.

Resources and the endpoint outlive submitted jobs; pending-frame source mutation is rejected. Static endpoint contacts reuse ordinary solver colouring, overflow handling,
sleep islands and articulation contact paths.

`Engine::StepProfile::m_terrain_gpu_ms` is the sum of GPU timestamp intervals around the terrain
contact stage and resolver-dispatch update across internal substeps. It excludes other physics,
host recording/waiting, query readback and rendering. Other engine timing fields remain host timings.
The CPU evaluator below remains device independent.

`TerrainCollisionTests` runs actual GPU primitive/compound contacts, independent FP64 hollow
normal/depth checks, a known off-centre impulse, energy loss, resting/substepped trajectories,
floating-articulation contact, quickout, source lifetime and explicit capacity/domain failures.
`TerrainSleepTests` compares identical 16-box stacks on ordinary ground and flat sampled terrain for
60 simulated seconds with four substeps per frame. It checks sustained sleep over the final ten seconds,
reports sleep/wake/island transitions and residual velocity maxima, and keeps a distant body awake to
exclude the engine's all-asleep early exit. Other fixtures cover isolated resting support, first-impact
terrain support, force waking and whole-tree sleep. `RigidContactSleepTests` checks low-speed contact
and meaningful impact waking without terrain. Ordinary rigid-contact impulses leave the sleep decision
to the post-resolve sleep pass; intermediate support impulses do not reset resting history.

### Ordinary CPU queries

```cpp
#include "pr/physics/terrain/landscape/baseline_surface.h"

using namespace pr::physics::terrain::landscape;
auto surface = BaselineSurface(BaselineSurfaceConfig{.m_seed = 42});
auto sample = surface.Sample(BaselineSurface::Position{-125.5, 300.0});
auto const& recipe = surface.Recipe();
```

Link `physics-static.lib`. Consumers of `physics.dll` use the context-free
`Physics_Landscape*` functions in `physics-dll.h` instead. The ordinary public header
does not include physics engine, device, queue, or GPU resource headers. The
existing `Config()`, scalar/batch `Sample()`, surface result, material identifiers,
seed expansion, and double-valued configuration remain the CPU interface.
Batch input/output spans must have equal lengths. They are borrowed only during
the call; order and scalar results are preserved. A failing element can leave an
already-written prefix, as with scalar iteration.

### Terrain decals

`WithDecals(span<TerrainDecal const>)` returns a copy of the surface with flat
circular pads applied (for example, building platforms). Each decal is flat at
`m_height` within `m_pad_radius` of `m_centre`, and eases back to the surface
with a smoothstep weight `w` by `m_blend_radius`. Overlapping decals combine
independently of order: with `P = prod(1 - w_i)`, the height is
`P * h_surface + (1 - P) * sum(w_i * h_i) / sum(w_i)`. Gradients are analytic, so
`Sample` heights, slopes and normals stay consistent. Decals change only height
and slope; materials and land weights come from the surface underneath.

`WithDecals` throws `invalid_argument` for non-finite values, a negative pad
radius, a blend radius not greater than the pad radius, or more than
`MaxDecalCount` decals. The decal list is part of the surface value; the recipe is
unchanged. Engine contacts use `Engine::TerrainDecals` (`Physics_EngineTerrainDecalsSet`
in the DLL), which replaces the decal list of the current terrain.

### Exclusion volumes

Exclusion volumes remove the terrain surface, the water surface, or both inside
them, for caves, tunnels, dry docks and boat hulls. The shapes, containment tests,
spatial index and blob format are shared geometry (`pr/geometry/exclusion_volumes.h`,
`pr::geometry`): a volume is a sphere, box, capsule (local Z axis) or convex hull
(at most `ExclusionMaxHullPlanes` = 64 face planes) with a world position,
rotation and a non-zero mask of selection bits. Boundaries are inside, and
overlapping volumes form a union. `geometry::ExclusionSet` validates and indexes
volumes in a uniform XY grid; `Contains(point, mask)` is the CPU reference test.

Physics gives the selection bits their meaning in
`pr/physics/terrain/exclusion_masks.hlsli`: `ExclusionMaskTerrain` (1),
`ExclusionMaskWater` (2) and `ExclusionMaskBoth` (3). Physics rejects a mask that
is zero or has any other bit (`ExclusionMaskValid`).

`WithExclusions(volumes)` returns a copy of the surface whose terrain exclusions
are the volumes with the terrain bit (water-only volumes are ignored, so one list
can serve both). The solid is everything below the height field less the union
of the volumes. `Sample` still returns the full height field. `Excludes(point)`
reports removed solid, and `SurfaceExcluded(xy)` reports whether the surface
point at `Sample(xy).m_height` is removed. `RayCast` does not hit a removed
surface point; the ray continues through the hole. Engine contacts skip any
sample inside a terrain volume, so bodies fall through holes and move freely
inside the removed region. Use `Engine::TerrainExclusions`
(`Physics_EngineTerrainExclusionsSet`), which replaces the exclusions of the
current terrain while keeping its decals. Decals and exclusions are independent.

Water exclusions are separate engine sets: a static set (`WaterExclusions`) and
a dynamic set (`DynamicWaterExclusions`) intended to be replaced every step, for
example a moving hull. A buoyancy cell centred inside a water volume is dry; it
receives air drag only. `WaterExcludes` and `WaterWet` give the matching CPU
queries. The ocean renderer in game-systems takes the same blob format
(`OceanSurface::SetExclusions` / `SetDynamicExclusions`) and discards water
pixels inside the volumes. That is visual only; it does not change ocean height
queries, foam, spray or shadows.

## Shader stages

```hlsl
#include "pr/physics/terrain/landscape/baseline_surface.hlsli"

// The consumer chooses all resources, register assignments, and lifetime policy.
StructuredBuffer<BaselineRecipe> terrain_recipes : register(t3);

// Inside either a vertex or compute entry point:
// BaselineResult sample = BaselineEvaluate(terrain_recipes[0], world_xy_double);
// Use sample only when sample.m_status == 0.
```

Upload the bytes of `surface.Recipe()` as **one StructuredBuffer element**, not a
legacy cbuffer. Bind the buffer as read-only shader data. The evaluator itself
declares no registers, buffers, UAVs, barriers, thread groups, or dispatch
intrinsics. It allocates no storage and performs no caching.
The C++ form of the shader entry is
`pr::physics::terrain::landscape::shared::BaselineEvaluate`.

### Precision and hardware requirements

* DXC, HLSL 2021, shader model **6.0 or newer**, compiled with **`-Gis`**.
  Both optimized and unoptimized strict compilation are tested.
* Require D3D12 `DoublePrecisionFloatShaderOps`, `Int64ShaderOps`, and a sufficient
  shader model. DXIL additionally declares **double-precision extensions for
  11.1**; pipeline creation must succeed on the target device.
* CPU evaluation remains FP64. HLSL field arithmetic defaults to FP32.
  Define `PR_TERRAIN_FP32=0` before inclusion to compile the same arithmetic
  with FP64 fields for a standalone shader consumer or precision comparison.
  Precision selection is compile-time, with no runtime fallback.
* World coordinates, frequency, lattice/seed phase, the additive height datum,
  and structured-buffer representations remain FP64. Seeds and signed lattice
  coordinates retain the original 64-bit hash; there is no replacement hash.
  Local lattice fractions are converted only after subtracting the double floor;
  seed-dependent slices near 65536 therefore retain their phase.
* HLSL's float-only `floor` and `sqrt` overloads are not used for double queries.
  Floor uses checked integer conversion. The square-root boundary uses native
  `std::sqrt` on the CPU. HLSL normalizes the double mantissa into `[1,4)`, uses a
  float reciprocal-root seed, then performs two double Newton refinements and
  restores the exponent. The float seed does not determine output precision;
  exponent-range tests include subnormals and the maximum finite double.
  FP32 rounded ridges use the native float square root. No terrain formula
  differs between the language front ends.
* Constants use the selected arithmetic type, with explicit double constants
  where phase requires them. Conversion to a renderer's float vertex position
  belongs **after** terrain evaluation.

These requirements exclude some devices and can be slow on consumer GPUs.
No cross-device bit identity or frame-time budget is claimed.

The easing polynomial is evaluated by midpoint symmetry, and its derivative as
`30*t*t*(1-t)*(1-t)`. This avoids cancellation near one in both languages without
changing the polynomial or the seed landscape. Original CPU goldens retain their
unchanged `1e-12` mixed tolerance. The final datum is added in double outside
FP32 field reduction, so a large altitude offset does not quantize local relief.
Corner gradients use a packed two-bit-per-component encoding of the original
16-entry table, shared by both languages and checked independently in CPU tests.

The measured acceptance gates are **absolute height error <= 0.001 m**, **absolute
error in each XY gradient component <= 1e-4**, and **normal-vector difference
length <= 1e-4**. No tolerance scales with reference height, including high datum
and near-zero/cancellation cases. These are gates on the representative matrix,
**not universal error bounds for arbitrary supported configurations**.

On an NVIDIA GeForce RTX 3080 Ti with DXC 1.8 (DLL 1.8.2407.7), both strict
`-Od` and `-O3` passed the same matrix. FP32 maxima were 0.307110 mm in height,
`5.139115e-5` in DX, `5.219188e-5` in DY, and `3.769469e-5` in normal-vector
difference length. Normals were formed on the GPU using the selected arithmetic
precision and read back, not reconstructed from GPU derivatives on the CPU.
FP64 GPU maxima were `9.095e-13` m, `3.553e-15` in either gradient component, and
`1.259e-15` in normal-vector difference length. Original CPU golden tolerances
remain unchanged.

### Input and failure contract

XY positions are metres; height is metres; derivatives are `dh/dx`, `dh/dy`.
The default recipe accepts the inclusive square `[-1e6, +1e6]` on each axis,
not just the four-kilometre disk used by the demonstration. A configured positive
finite coordinate limit replaces that bound.

Configuration validation retains the existing finite/positive field and
`[1, 8]` octave checks. Intermediate noise coordinates must remain finite and in
`[-2^63, 2^63)` so conversion to signed lattice coordinates is defined. The final
height and derivatives must be finite. Extreme finite parameter combinations
can exceed these arithmetic limits; a positive wavelength alone is not a promise
that all combinations are representable. FP32 fields have the usual narrower
finite range and underflow behaviour; nonfinite output remains status 2.
Finite output alone does not promise a fixed absolute error for ill-conditioned
recipes. The CPU configuration and double-query range are unchanged.

CPU queries retain `invalid_argument` for nonfinite coordinates/configuration
and unequal batch lengths, and `out_of_range` for coordinates beyond the configured
limit. Unsupported evaluation arithmetic throws `runtime_error`.

The shader result has status:

| Status | Meaning |
|---|---|
| 0 | Valid height, derivatives and material |
| 1 | Nonfinite or out-of-range input coordinate |
| 2 | Unsupported evaluation arithmetic or octave count |

Failures have zero height/derivatives and material `-1`. **They are not a terrain
plane or a successful contact.** Consumers must check status. Recipes are trusted
CPU-prepared inputs; arbitrary forged buffers are not a second configuration API.

### Layout and resource bounds

All layout fields are declared once in `baseline_types.hlsli`, with C++ size,
alignment, offset, and trivially-copyable assertions.

| Record | Bytes | Layout |
|---|---:|---|
| `BaselineBand` | 56 | Six doubles, `uint32` seed, `int32` octave count |
| `BaselineRecipe` | 488 | Eight bands, four doubles, material `int32`, reserved zero `uint32` |
| Query `double2` | 16 | X then Y |
| `BaselineResult` | 32 | Height, DX, DY doubles; material `int32`, status `uint32` |

Band order is regional base, region selector, region uplift, plains, hills,
mountains, warp X, warp Y. Recipe and band alignment is 8 bytes. Reserved bytes
are zero-initialized during preparation.

Each query evaluates at most 64 noise octaves, each with eight lattice corners.
Time is O(sum of octave counts); auxiliary storage is constant and contains no
input-sized arrays or recursion. CPU batches are O(N) with caller-owned storage.

The native hardware proof helper limits a synchronous batch to **4096** queries,
rejecting larger inputs before narrowing or allocation; empty batches allocate
nothing and dispatch nothing. It owns three default-heap resources
(`488 + 48*N` logical bytes), job-fence-owned upload/readback slices
(`488 + 48*N` bytes), two timestamp-query slots and 16 readback bytes, and a `32*N`-byte returned CPU vector. D3D12 heap alignment
and the shared fixture's bounded transfer-pool blocks add allocation overhead.
Results are copied before resources and slices are released; only one batch is
in flight. Production consumers own their own bounded scheduling policy.

## Single-precision local evaluator

```hlsl
#define PR_TERRAIN_FP32 1
#include "pr/physics/terrain/landscape/baseline_surface_local.hlsli"

// The consumer chooses the register, the byte offset and the lifetime of the recipe bytes.
ByteAddressBuffer terrain_local : register(t3);

// float4 weights; // (plains, hills, mountains, basin), summing to one
// BaselineLocalResult sample = BaselineEvaluateLocal(terrain_local, 0, world_xy - origin_xy, weights);
// Use sample only when sample.m_status == 0.
```

`BaselineEvaluateLocal` samples the same surface with **no double-precision
arithmetic**, for renderers that should not require FP64 shader support and for sampled world contacts. The CPU
prepares `surface.LocalRecipe(origin_xy, radius_m)` (2480 bytes,
`BaselineLocalRecipe`) and the shader samples positions relative to `origin_xy`.
Local positions must satisfy `|x|, |y| <= radius_m`.

The preparer stores each octave's lattice phase at the origin as an exact
integer cell plus a float fraction, so the shader adds only `local * frequency`
in float. Position error is therefore about one float rounding of `local`,
independent of how far the origin is from zero. Lattice cells stay in 32-bit
integers; the 64-bit seed hash is unchanged, so shaders still need
`Int64ShaderOps`. The blend arithmetic (`BaselineCompose`) and noise core
(`NoiseCellWithDerivatives`) are shared with the double-precision evaluator.

The preparer throws `invalid_argument` for a non-finite origin or non-positive
radius, and `out_of_range` when the square leaves the supported range or a
lattice cell would not fit in 30 bits. Status is 0 or 2, as above.

`TerrainBaselineGpuTests.LocalEvaluatorPrecisionAndStages` compares a 4 km
square at origins up to `(-995000, 995000)` against the CPU surface, and checks
that a vertex-stage consumer's DXIL declares no double-precision features. On an
RTX 3080 Ti the maxima were 2.0 mm in height and `6e-4` in each gradient component.
The gates are **3 mm in height** and **1e-3 in gradient**. The exception is the
`Lattice` stress recipe, whose 0.001 ridge roundness amplifies float error in the
slope by about 1/roundness (up to `0.07`); its gradient gate is `0.1`.

### Local decals

`surface.LocalDecals(origin_xy)` packs the decals, relative to `origin_xy`, into a
`ByteAddressBuffer` blob. `terrain_decals.hlsli` describes the layout: a 32-byte
header, a uniform cell grid, and 32-byte records. After `BaselineEvaluateLocal`,
call `BaselineApplyDecalsLocal(buffer, offset, local_xy, result)` to apply them
with the same math as the CPU surface. Points outside the grid are unchanged.
A surface without decals produces a header-only blob, so consumers can always bind
one. `TerrainDecalGpuTests` compares the shader result with the CPU surface.

### Local exclusions

`surface.LocalExclusions(origin_xy)` (or `geometry::ExclusionSet::Local`) packs the volumes
into a `ByteAddressBuffer` blob described by `pr/geometry/exclusion_volumes.hlsli`: a 48-byte
header, a uniform cell grid of (first, count) pairs, an index list, 96-byte
records and the hull planes. X and Y are relative to `origin_xy`; Z is absolute.
`ExclusionContains(buffer, offset, position, mask)` returns true when the
position is inside any volume whose mask shares a bit with `mask`. An empty set
gives an all-zero header, so consumers can always bind one. External shaders
include the header directly; C++ can validate an untrusted blob with
`ExclusionBlobWellFormed`. The geometry `ExclusionVolumeTests.BlobMatchesCpuContains`
compares the blob reader with `ExclusionSet::Contains`; `TerrainExclusionTests`
covers the physics use.

## Validation

The component tests are imported by `projects\tests\unittests\unittests.vcxproj`.
`TerrainLandscapeTests` covers pre-refactor golden values, scalar/batch/error
behaviour, derivatives, normals, and concurrent CPU reads. `PerlinNoiseTests`
covers the shared noise generator, including periodic derivatives.
`TerrainBaselineGpuTests` compiles vertex and compute consumers through DXC and
executes/readbacks field and normal compute probes on D3D12. It also checks easing
analytically and double roots across the exponent range. The shared, bounded
test-only transport is `src/unittests/terrain_gpu_probe.h`, backed by the existing
`shared_gpu.h`; neither field test nor `baseline_probe.hlsl` includes sphere
contacts, Engine, or throughput definitions. Separately owned contact/throughput
fixtures are not part of this evaluator proof. No rendering, window, timing
campaign, or performance claim is involved.

Use VS2026 v145 Debug, suppress the runner's broad post-build Quick suite, then
pass class filters positionally:

```powershell
& $msbuild projects\rylogic\physics\physics.vcxproj /p:Configuration=Debug /p:Platform=x64 /p:RunUnitTests=false /p:RylogicGeneratePackageOnBuild=false
& $msbuild projects\tests\unittests\unittests.vcxproj /p:Configuration=Debug /p:Platform=x64 /p:RunUnitTests=false /p:RylogicGeneratePackageOnBuild=false
& projects\tests\unittests\obj\x64\Debug\unittests.exe TerrainLandscapeTests TerrainBaselineGpuTests PerlinNoiseTests
```

Each precision/compiler combination covers **62,125 query records**: five seeds
(`0`, `42`, `12648430`, `4294967295`, default `2772335137`) times five recipes
times 2485 positions. Both precisions and compiler modes give **248,500 field/normal
comparisons**; separate field/normal dispatches evaluate 497,000 terrain queries
before the small auxiliary/error tests.

Recipes are default; zero warp with eight octaves in all fields, negative hills
persistence and 0.001 ridge roundness; cancellation at `(731234.5, -642198.25)`;
a 7000 m datum shift; and changed warp amplitude/detail wavelengths/lacunarity/
ridge roundness. The exact fixed parameters are in `ProbeConfig`.

Every recipe samples a 33-by-33 grid over the full inclusive `[-1e6,+1e6]` square
and one deterministic jittered point in each of its 1024 cells. Another 240
positions bracket first/highest-octave lattice boundaries near five widely
separated coordinates (zero warp makes these detail-field boundaries).
132 positions check millimetre variation near zero, 4 km, the distant cancellation
point, and a distant domain corner. This is broad spatial sampling, not exhaustive
terrain coverage. The matrix is fixed independently of observed errors.

Negative controls require rejection of a 1.01 mm height error at a 7000 m datum,
independent DX/DY errors of `1.01e-4`, and a unit normal whose X/Y differences are
each `8e-5` but whose difference length is greater than `1e-4`. Inclusive threshold
acceptance and nonfinite rejection are checked too. Invalid coordinates,
unrepresentable lattice inputs, malformed octaves, FP32 overflow, empty batches,
and capacity errors remain explicit tests in both compiler modes.
Logs print the actual adapter, loaded DXC identity, compile flags and bytecode
sizes, recipe/seed/sample counts, failures, and all absolute maxima.

The focused runner passed 15 tests. A separate native Debug consumer was also
compiled directly with `baseline_surface.cpp` and the public CPU header, without
linking physics/compute libraries or including Engine/sphere-terrain headers.
Its source goldens and distant queries passed. The detailed native evidence and
evaluator-only file/hunk manifest are in the component's ignored
`obj/terrain-evaluator-final-report.json`. A selected-tree build is required when
assembling the independent evaluator commit from a mixed working tree.

Vertex compilation proves stage compatibility, not rendered vertex parity.
Erosion-derived features, physics contacts, and renderer integration are outside
this baseline evaluator.
