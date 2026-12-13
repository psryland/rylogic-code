# Shared surface quadrature

`surface_sampling.h` builds a primitive-local `surface::Plan` from a collision box, sphere,
line/capsule, triangle, or polytope. `surface_sampling.hlsli` emits its points, outward normals, and individual
area weights. **The emitter is the same source compiled as C++ and HLSL.** It has no water,
rigid-body, interior-tetrahedron, or terrain-collision dependency.

## Sample requests and policies

`BuildPlan(shape, request)` takes a `surface::SampleRequest`, measured in shape-local length units (metres in physics):

* `m_tolerance` is the largest acceptable gap between the sampled surface and the true surface where it meets the counterpart surface.
* `m_finest_detail` is the smallest radius of curvature of the counterpart surface (terrain bumps, waves, a wall's radius). Infinity means flat.
* `m_min_spacing` and `m_max_spacing` limit the result.

Each patch direction gets its own spacing from `request.Spacing(r)`, where `r` is the primitive's own radius of curvature in that direction
(infinity for box faces, triangles and segments, the radius for spheres, and the radius around a capsule or cylinder). Two surfaces with radii
`R` and `r` sampled `h` apart can hide a gap of about `h^2 (1/R + 1/r) / 8` between the samples, so the spacing is
`sqrt(8 e / (1/R + 1/r))`, clamped to `[m_min_spacing, m_max_spacing]`. Two flat surfaces hide no gap and use `m_max_spacing`.
**This is an estimate, not a proof.** It is close only when `m_finest_detail` bounds the counterpart's curvature over the gap, and the gap can
exceed the tolerance where `m_min_spacing` forces a larger spacing. `SampleRequest::Fixed(spacing)` sets both limits to one spacing, which makes
the tolerance and detail irrelevant; `request.Scaled(k)` multiplies every resulting spacing by `k`. Invalid requests throw at `BuildPlan`.

Consumers own a `surface::SamplePolicy` per counterpart surface: its finest detail and spacing limits. `policy.Request(extent)` gives the request
for a body whose **whole compound shape** has bounding-box diagonal `extent` (`surface::BodyExtent(root_shape)`). The tolerance is
`BodyTolerance(extent) = max(0.005, 0.001 * extent)`, so a large body accepts larger gaps in proportion to its size, and every primitive of one
compound shares one request. The default policy, like `SamplePolicy::Fixed(surface::DefaultSpacing)`, uses the shared fixed spacing **0.16 m**
for every body; `BuildPlan`'s default request is `SampleRequest::Fixed(surface::DefaultSpacing)`. Buoyancy defaults to its own fixed
`buoyancy::DefaultSurfaceSpacing`, 0.25 m (see below). Counts follow geometry and the request; they are not a budget.

In exact arithmetic, every surface cell has diameter at most the larger spacing of its two directions, and every surface point is
within half of that of an emitted node. With a fixed request every cell diameter is at most `spacing`. Distances are planar on flat faces and **geodesic on spheres**.
Single-precision construction/emission adds ordinary coordinate-scale rounding error. Rigid
shape-to-root and root-to-world transforms preserve these bounds. For uniformly scaled rigid bodies, `policy.Request(extent, scale)` chooses
the tolerance from the physical size, then converts it, the counterpart curvature radius, and both spacing limits into prototype units.
Terrain, cylinder and water therefore use the same physical lattice as a directly sized hull. Sampling variants share the immutable collision
geometry; only sample descriptors, cull bounds and visibility masks depend on density. On emission, positions and primitive offsets scale by
the body's multiplier, normals are unchanged, and each patch's area weights scale by its square. The body's world pose remains rigid.
World-contact variants reuse a lattice when the prototype and patch division counts match. Water can also share the lattice of an adjacent
scale when its patch descriptors and sibling masks agree. Both pipelines compact their resident streams when sizes leave the active population;
GPU allocation capacity is a high-water mark, not a record of historical scales. Dispatch limits never coarsen the requested spacing.
The contract concerns primitive surfaces before application-specific wet/union filtering.

Every non-degenerate face includes its real vertices and covers its edges as well as its interior.
Coincident contributions from different faces are intentionally separate, with their own face normals
and represented areas. Do not average sharp normals before applying a nonlinear force. Artificial
triangle-strip boundaries and cube-map seams can also have coincident contributions; these represent
adjacent integration regions, not additional surface area. A future position-only contact consumer
may reduce positions separately; terrain contact selection belongs to the engine, not this emitter.

For unchanged geometry and request, primitive-local ordinal, position, normal, and weight are
deterministic. A different request changes the grid counts, and so the ordinal-to-position and weight mapping; anything derived from ordinals
(such as visibility masks) must be rebuilt with the plan. Surface identities do not depend on body registration IDs or frame order. Compound
callers enumerate primitive children in their existing order and apply each child's shape-to-root
transform once. Build plans directly from the primitive geometry.

## Geometry and weighting

In this section `spacing` is the spacing of the direction being subdivided (see above).

* **Boxes:** each face has a tensor-product rectangular grid. For edge lengths `a,b`,
  `nu = max(1, ceil(sqrt(2)*a/spacing))`, and likewise for `nv`. Hence the cell diagonal is at most
  spacing and rounding to the nearest grid node is within half that distance. A node receives one
  cell area in the interior, half on a boundary, and a quarter at a face corner. Per-face area and
  first moments are exact before floating-point rounding.
* **Triangles/polytope faces:** split a triangle at the altitude to its longest edge. Each resulting
  right triangle has perpendicular legs `L >= H`. Divide the long leg into
  `n = ceil(2*hypot(L,H)/spacing)` tapered strips. Strip `i` has initial height
  `hi = H*(n-i)/n` and `mi = ceil(2*hi/spacing)` subdivisions across its width. Its two columns use
  the same normal, including on all original edges. Along either grid parameter the displacement
  is at most half the requested spacing, so a cell's diameter is at most spacing and rounding both
  parameters gives the half-spacing coverage bound. Subdivision counts decrease towards the tip;
  an elongated thin face does not allocate a longest-edge-squared triangular lattice.
  Each strip integrates its bilinear nodal basis against its linearly varying width. With
  `t = 1/(n-i)` and `J = (L/n)*hi`, the column factors are `(3-t)/6` and `(3-2t)/6`, multiplied by
  the across-width trapezoid weights and `J/mi`. The collapsed tip's coincident nodes are combined
  into one weight `J/6`. This preserves area and first moments, including for slender triangles.
* **Spheres:** project the six faces of a unit cube radially onto the sphere. Each face uses
  `n = ceil(2*sqrt(2)*radius/spacing)` subdivisions in both directions. Radial projection from a
  cube face to a radius-`r` sphere has differential length at most `r` times the planar length,
  proving the geodesic bounds. The area-density variation is bounded by `3*sqrt(3)`, independent of
  resolution; there is no latitude/pole clustering. Each node owns a quarter of each incident
  spherical cell. Cell areas are exact spherical solid angles, computed from two spherical
  triangles using edge differences to avoid cancellation. Areas sum to `4*pi*r*r` and the
  construction has cube/antipodal symmetry. Non-constant integrands remain quadrature approximations.

* **Lines/capsules:** a positive radius uses two cube-mapped hemispheres and a periodic cylinder grid.
  Hemisphere patches inherit the sphere's conservative subdivision bounds. Cylinder axial and arc-length
  steps are at most `spacing/sqrt(2)`; trapezoidal axial weights and periodic angular weights sum to
  `2*pi*r*length`, and the hemispheres sum to `4*pi*r*r`. Equator contributions remain separate.
  A zero-radius line uses endpoint-inclusive subdivisions of length at most spacing, with zero area
  and zero normal. A zero-length capsule has only its hemispheres.

Zero-area triangles emit their longest segment (one point if collapsed); zero-radius spheres emit
one point. These samples have zero area and zero normal, so they add no surface force while preserving
geometric contact coverage. Boxes require strictly positive
extents, matching the collision shape's construction invariant; invalidated zero-extent boxes throw
at the sampler boundary instead of being treated as supported plates. Unsupported primitives,
negative/non-finite dimensions, invalid spacing, overflowing
geometry, indistinguishable float grid steps, and underflowing area weights throw `std::runtime_error`.
Nonzero area that cannot be represented must not be replaced with arbitrarily weighted corner samples.

## Cost, limits, and buoyancy integration

A patch is **96 bytes**, not a stored full sample cloud. Boxes and spheres retain six patches
(576 bytes); triangle faces retain `O(perimeter/spacing)` strips. Construction is linear in patch
count, with a count-validation pass before allocating a right triangle's strip records. Emission
is allocation-free and uses a binary search over primitive-local cumulative patch counts:
`O(log patch_count)` plus constant generation work. Sphere weights require trigonometric evaluation;
no speedup over another sampler is claimed.

Sample counts grow as `O(area/spacing^2 + perimeter/spacing + face_count)`. For a fixed 0.1 m request:

| Primitive | Samples |
| --- | ---: |
| 1 x 1 x 1 m box | 1,536 |
| 2 x 2 x 1 m box | 3,720 |
| 2 x 2 x 2 m box | 5,400 |
| Radius 1 m sphere | 5,400 |
| 2 m cube or radius 1 m sphere at 0.035 m spacing | 40,344 |

No count is silently truncated. A grid dimension above 1,048,576, a primitive/hull population above
`0x7fff0000`, or patch-buffer bytes beyond signed 32-bit addressing is rejected explicitly.
Area-weight lower bounds must remain in the normal float range. These are representability/resource
limits, not quality controls; callers must choose a coarser request or smaller geometry after rejection.
Allocation/device resource failures propagate normally. Extremely large valid sample populations
can still be expensive and are not a real-time latency guarantee.

`WaterConfig::m_surface` (a `surface::SamplePolicy`) is part of the immutable shape-cache key: a changed policy invalidates every cached shape,
and each sampling variant's request comes from the policy and the physical size of its whole hull, so a shape/scale entry stays valid while the policy is
unchanged. It defaults to `SamplePolicy::Fixed(buoyancy::DefaultSurfaceSpacing)` (0.25 m). Its `m_finest_detail` is the smallest radius of
curvature of the water surface; the water field does not supply one, so the application chooses it.
Buoyancy has no volume samples: the water pressure (lift), added mass, damping and drag are all integrated over the surface samples.
Buoyancy plans come from `buoyancy::BuildHullSurfacePlans(hull, policy)`, which builds `surface::BuildPlan` for every primitive of a hull with
one request from the whole hull's size, and refines that request with `Scaled` until the hull has at least `buoyancy::MinSurfaceSamplesPerHull`
(128) visible samples. The refinement scales the spacing limits too, so it can go below the policy's minimum spacing. A light body floats with a
shallow draft, so only the few cells near its lowest point are wet, and too few cells give a wrong floating height and false torques. A hull
that already has 128 visible samples keeps exactly its policy request, so large hulls, and compounds of many small primitives, get no extra
samples. Terrain and other `surface::BuildPlan` callers do not get this minimum. A coarser policy changes the integration, not only the sample
count, so trajectories change; the CPU/GPU parity tolerances compare the two paths on the same plan, not a coarse plan against a dense one.

Each wet surface sample stands for a cell of area `dA` whose vertical extent is `sqrt(dA) * sin(tilt)` (`buoyancy::SurfaceCellHeight`).
A cell crossing the waterline contributes its submerged fraction (`buoyancy::CellWetFraction`) and the mean depth of its wet part, so
the force changes continuously with depth; cells on steep faces wet gradually and horizontal cells wet as a step.
Per wet cell, with `n` the outward normal and `depth_area` the wet area times the wet depth:
- The hydrostatic pressure force is `-rho g (1 - (1 + Ca) grad . up) depth_area n`; only its vertical part is summed as force.
- The cell also stands for the vertical water column above it, of volume `dvol = -(n . up) depth_area`, acting at the column
  centre. The horizontal force is that column's share of the dynamic pressure gradient, `-rho g dvol (1 + Ca) grad_lateral`, and
  the column also carries the added mass `Ca rho dvol` and the linear/angular volume damping. Summing columns gives the wet
  volume and its centre, which are exact for a closed hull below a flat surface.
- Tangential skin drag uses the wet area. Its coefficient (default 0.01) is a skin-friction value; it is not raised to stand in for the other drag terms.
- Air form drag uses the same windward model and Cd on the dry part of each cell, relative to the still air in `WaterConfig::m_air` (`physics::Air`, density 1.2 by default). Primitives entirely above the water are not evaluated, so this covers only floating bodies.
  It matters for light bodies with a large area above the water. Primitives entirely above the water are not evaluated, so they feel no air drag.
- The signed waterline stiffness is `rho g wet_area (-n . up)`.

`BuoyancySampleDensityTests::SampleDensitySweep` (Extended | Stress) measures the floating behaviour (drop, tilt, push and wave
responses of four shapes) across a grid of surface spacings against a dense reference, and reports where the default sits on that grid.
Terrain keeps its separate default policy; explicit caller policies remain available.
`SamplerConfig::m_surface` (a `surface::SamplePolicy`) controls each CPU oracle evaluation, which must receive the same policy as the GPU path; `SampleHull` takes no separate
sample count and there is no alternate Halton surface path.

GPU surface threads stream all ordinals using grid-stride loops. At most 128 groups per hull produce
reduction partials, regardless of sample count; the limit is on **partial storage, not emission**.
Each group has 256 threads; a hull receives `clamp(ceil(sample_count/256), 1, 128)` groups. Flattened
groups map to their owning hull through an uploaded index array, tiled across dispatch X/Y when
needed. Each group writes one 220-byte partial, and one 128-thread group per hull reduces them.
Hull-count, cumulative count, and patch-upload bounds are checked before allocation or dispatch.
Per-primitive exclusive sample ends allow binary primitive lookup without changing primitive-local
ordinals; equal ends skip fully hidden primitives. Union classification is cached with the shape:
wholly hidden patches are removed, and remaining ordinals use a visibility bit mask rather than
repeating sibling containment for every frame.

Buoyancy is applied with a linearly implicit step. Each sample adds its damping rates and waterline stiffness to per-hull
moment sums, from which the reduce builds a coupled 6 x 6 (linear and angular) Jacobian. The body's force and torque are
replaced by the effective values of solving `(I + (h (D + (h/2) K + beta K_heave + C_wave) + M_a) M^-1) W_eff = W + predictor + F_rad + F_wave`,
so stiff drag and buoyancy on light bodies cannot overshoot and launch the body. Diagnostics report the sampled wrench, before the implicit solve.

The wave model includes the hydrodynamic terms that keep floating bodies on moving water:
- Each wet cell feels the dynamic pressure gradient of the water field, including the vertical fluid acceleration, scaled by
  `1 + m_added_mass_coefficient` (the displaced fluid plus the entrained added mass, like the Morison inertia coefficient).
- The added mass `M_a = Ca * rho * V_wet` (`m_added_mass_coefficient`, default 0.5) also enters the implicit solve, so a light body's
  response to water forces is limited by the fluid it must accelerate.
- The waterline predictor measures how fast the body is being immersed relative to the moving surface: `-(v . N - dh/dt)`, with
  `N = up - grad(h)`. It uses the surface's own slope and rise rate rather than the water particle velocity, which decays with depth
  and would underestimate how fast a trough-to-crest surface rises.
- Heave radiation damping (`m_radiation_damping`, default 1) models the energy a heaving body loses by making waves. The rate uses the
  long-wave estimate `B = rho omega^3 A^2 / (2g)`, from the hull's waterline stiffness and mass, and is applied implicitly along `up` only.
  Applying it to the rotational stiffness would turn small asymmetries in the sample layout into false spin.
- Wave-making resistance (`m_wave_resistance`, default 1) is the drag a body feels from the waves it makes while moving through the water.
  The hull's weight is treated as a Gaussian pressure patch on the surface, with spreads taken from the waterplane moments, and the
  linear-theory resistance of a patch moving at speed `U` relative to the water under the hull is integrated by `WaveResistance` in
  `pr/physics/buoyancy/wave_resistance.hlsli`. The force is zero for slow bodies, peaks when the made waves are about as long as the
  hull (`U ~ sqrt(g L)`), and falls as `1/U^2` for fast bodies. It is applied implicitly as a horizontal damping `C_wave = R/U` about
  the water velocity (`F_wave`), at the centre of mass. Linear theory overestimates the resistance of blunt hulls; the config scales it.

Sibling-cull tests approximate discontinuous boundaries. An overlapping/abutting primitive seam can therefore have
spacing-dependent quadrature error, and the linear wet-fraction model is an approximation for curved or tilted cells; exact
clipped CSG reconstruction is not promised. Refining spacing reduces this error. Per-face area conservation alone is not a proof
of integrated force or torque accuracy.

### Buoyancy lookup investigation (2026-12-10)

The existing sandbox fixtures were measured unchanged on an RTX 3080 Ti using the x64 Debug host
and optimised runtime HLSL. Run `physics-sandbox.exe -scenediag -scene <scene.json> -steps 360
-report 60 -engine_profile -quiet` from the repository root; the scenes below are in
`projects/tests/physics-sandbox/scenes`. Means below use reports at steps 180, 240, 300 and 360.
Captures held an exclusive load-coordination lease; GPU clocks were 1365 MHz around the runs.
These are short deterministic simulation runs, not sustained real-time throughput measurements.

| Scene | Maximum samples/hull | Maximum primitives/hull | Linear lookup GPU ms | Binary lookup GPU ms |
| --- | ---: | ---: | ---: | ---: |
| `floater.json` | 13,372 | 4 | 0.04431 | 0.04426 |
| `buoyancy_boats.json` | 28,799 | 24 | 0.24321 | 0.23298 |
| `buoyancy_stress_1000.json` | 8,254 | 1 | 1.11904 | 1.11645 |

The timing columns average two runs per implementation in an A-B-B-A sequence with identical
temporary sampling/reduction timestamp instrumentation. Compound boats improved about **4.2%**
(0.0102 ms of total buoyancy GPU time); sampling fell from about 0.2233 to 0.2131 ms while reduction
stayed near 0.0199 ms. The controls show no material change. Two final runs without the temporary
instrumentation measured boats at 0.23318 and 0.23390 ms, versus the earlier uninstrumented baseline
of 0.24358 and 0.24353 ms; these final runs were not interleaved with a rebuilt baseline.
Whole-physics Debug timings were noisy, so no whole-step or frame-rate improvement is established.
The change adds no buffers or partials and leaves the 20-byte primitive record size unchanged.

No measured fixture exceeded 32,768 samples per hull, so replacing the capped grid-stride schedule
with fixed chunks and a larger reduction was not justified. This does not establish the workload
distribution of runtime-generated compound trees: the cap is per whole body, not per leaf.
The focused `BuoyancyCompositeHostTests.GpuSurfaceStreamingAndCompoundParity` check passed against
the CPU oracle above the streaming threshold, including fully and partly submerged compounds with
leading, middle and trailing zero-count primitives. Its volume tolerance is 0.002 m3; force and torque
use relative tolerances of 0.1% and 0.3%, with absolute floors of 0.1 N and 0.2 N m.
All six reported rigid-state hashes matched across all baseline/prototype/final runs for each scene.
That is evidence for these fixtures, not a guarantee of bitwise identity on other devices or inputs.
Sample positions, weights, spacing, masks, integration equations and reduction order are unchanged.

Sample-count reduction remains a separate accuracy problem. Shared geometry bounds or patch
traversal can serve both terrain and buoyancy, but buoyancy must own its force/torque error acceptance,
waterline and exclusion discontinuities, and union-surface weights. A dry patch is not necessarily
zero-force because its air drag can still matter. The current whole-hull minimum refinement is
geometry-based, not adaptive water-field quadrature; no new hierarchy, sample order or shared API
was introduced by this lookup change.

### Buoyancy spatial-block assessment (2026-12-10)

The terrain's 32-ordinal sample boxes can classify buoyancy samples, but a terrain-rejected block and a dry buoyancy block do not mean the same thing.
An offline probe grouped each primitive's existing plan into consecutive runs of 32 ordinals, bounded the emitted positions with terrain's
coordinate-relative rounding slack, and added a vertical wetting margin of at least `0.5 * sqrt(maximum sample area)`.
This bounds the shader's orientation-dependent half-cell height. A box above the water's maximum height is dry; a box below its minimum height
is wet only when water exclusions cannot intersect it. Overlapping exclusions require the existing sample-centre tests.

The probe used the unchanged authored shape templates in `floater`, `buoyancy_boats` and `buoyancy_stress_1000`, with the same raw shape-array
construction as the sandbox. It compared fixed 0.25 m sampling with the body-scaled policy using limits 0.25 to 4 m. These fixtures have pure sine
waves, so `R = 1 / sum(abs(amplitude) * (2*pi/wavelength)^2)` gives finest details of 2.00857 m for floater/boats and 15.7223 m for stress.
The corresponding phase-independent height ranges are +/-0.7 m and +/-0.601 m about the zero water level.
This is not Petri's sharper, spatially varying sea. The stress scene's runtime-generated random polytopes were included in GPU timings below,
but not in this authored-template classification probe.

For each template and policy, seven vertical translations (-6, -3, -0.5, 0, 0.5, 3 and 6 m) and two X tilts (0 and 15 degrees) gave 140 cases.
Every visible sample in a classified block was checked against its individual, orientation-dependent cell margin.
All -6 m controls classified entirely wet, and all +6 m controls entirely dry. At zero translation and tilt, coarse-policy results were:

| Authored shape | Plan ordinals | Visible samples | Blocks | Visible samples in dry / wet / mixed blocks | Already height-dry individually |
| --- | ---: | ---: | ---: | --- | ---: |
| Floater box | 506 | 506 | 16 | 0 / 0 / 100% | 0% |
| Floater octahedron | 1,264 | 1,264 | 40 | 0 / 0 / 100% | 3.2% |
| Floater compound | 6,799 | 5,200 | 214 | 30.3 / 10.4 / 59.2% | 46.6% |
| Boat compound | 24,726 | 9,108 | 785 | 7.9 / 23.6 / 68.5% | 22.4% |
| Stress box template | 130 | 130 | 5 | 0 / 0 / 100% | 0% |

These are static-pose classification rates, not trajectory averages or percentages of removable GPU work.
Every sample in a dry block already avoids water-flow and exclusion evaluation through the shader's individual height test.
It can still contribute air drag, torque and damping. Wet blocks still need the water field, pressure, drag, added mass, stiffness and moment sums.
The existing whole-primitive support test also rejects fully dry primitives before sample emission.
Consequently these classifications alone do not prove any additional integration work is empty; a new compacted dispatch and reduction were not added.
Coarse small templates also have very few, entirely mixed blocks, making extra per-block storage and dispatch overhead particularly difficult to justify.

The existing pipeline was timed on revision `3cb57685727399174b733414397714895bb687b2`, using the same Debug host, optimised runtime HLSL,
360 steps and warmed reports as the lookup experiment. A fixed/coarse/coarse/fixed sequence used identical colliders and force parameters,
changing only the explicit sample policy in temporary scene copies:

| Scene | Fixed-policy total buoyancy GPU ms | Coarse-policy total buoyancy GPU ms |
| --- | ---: | ---: |
| Floater | 0.04415 | 0.04413 |
| Boats | 0.23365 | 0.20518 |
| Stress 1000 | 1.18218 | 0.33613 |

These are baselines for the already implemented body-scaled policy, not a spatial-block prototype or a new optimisation.
Changed plans change trajectories; they were not checked against a dense accuracy reference in this assessment.
The two repeated runs of each identical policy matched all six reported rigid-state hashes.
The host external-force stage (not isolated buoyancy preparation) averaged fixed/coarse 0.046/0.063 ms, 0.089/0.085 ms and 3.307/3.155 ms respectively;
these Debug CPU measurements do not establish a host-side gain.
Captures held an exclusive lease after pausing unrelated Teams GPU work. GPU clocks were 1365 MHz; nonzero desktop background activity remained.
No application frame-rate improvement is claimed.

The remaining open case is a real large felled-tree compound: no primitive-geometry export was available for this assessment.
Its terrain point dump is not a buoyancy fixture. Revisit block scheduling only with evidence of additional avoidable work on representative hulls;
aggregate patch integration would separately require force/torque error acceptance, waterline/exclusion handling and union-area preservation.
No sampling API, emitter, physics equation or production dispatch changed in this assessment.

## Sampled cylindrical world boundary

`Engine::CylindricalBoundary(std::optional<CylindricalBoundaryConfig>)` installs an inward-facing cylinder centered at `m_centre_x,m_centre_y`, with
radius `m_radius` in metres and material `m_material_id`. `std::nullopt` removes only the boundary. It is unlimited in height and works with or without
`Engine::Terrain`. The managed equivalent is `Engine.SetCylindricalBoundary(CylindricalBoundaryConfiguration?)`.

`GpuWorldContacts` owns one shapeless infinite-mass endpoint and the common sampling, instance upload, contact reduction, status, and solver-append path.
All physical primitive types and compound leaves retain their existing shape-to-root transforms and material IDs; articulation proxies use the same path.
Cylinder contacts use radial inward normals and exact tangent-plane depths, not a finite box ring, sphere-only approximation, or position clamp. Contact
spread is retained in the cylinder's tangent/vertical plane. Unchanged sleeping support is skipped; disturbed islands and source replacement retain normal
wake semantics.

The shared GPU pipeline requires FP64 and `Int64ShaderOps`, including when only the boundary is configured. Shader sources are embedded in the native DLL.

Terrain and boundary plans have separately indexed ranges in one cached patch stream. Each body's plans use requests from its whole root shape's
size: the terrain policy (`Engine::Terrain(surface, policy)`) and the boundary policy (`CylindricalBoundaryConfig::Policy()`, whose finest
detail is the boundary radius and whose limits are `m_min_spacing`/`m_max_spacing`, both 0.05 m by default). Adding the default boundary does **not** change
the default **0.16 m terrain** sample count. Both sets are generated only when a shape first participates or packed shape indices are invalidated.
Interior boundary queries use a conservative current-pose XY-bound rejection before enumerating samples. No previous-pose buffer or boundary-validation
dispatch is required. Terrain timestamps measure only terrain work, not wall contacts.

### Discrete contact invariant

The default boundary spacing is a fixed 0.05 m. Valid finite shape geometry and the current rigid pose determine contacts; speed, timestep, previous pose and
maximum penetration are not inputs to this calculation. Any representable positive sample depth is submitted to the ordinary solver. Callers choose
timesteps and operating conditions appropriate to their accuracy requirements; the reusable contact generator imposes no application motion policy.
This is a discrete, optionally substepped solver, not swept/continuous collision.
The forbidden region is the whole exterior of the cylinder; there is no outer face through which a body can emerge. A translating sphere cannot tunnel
through it like a thin wall and become valid again outside: its radial depth remains positive. Infinite thickness does not prove that arbitrary deep
overlap converges to a fully separated pose within a chosen solver iteration count.
An offset or nonspherical rotating leaf can leave the permitted region and return between sampled poses. A centred perfect sphere's rotation does not
change its occupied geometry, although it changes contact-point velocities and friction.

The caller owns valid shape/configuration input, integration and resolution own valid body poses, and the terrain evaluator owns its supported query
domain. Genuine failures identify the producing bounds/evaluator/sample stage, packed body/shape, sample ordinal and source detail. They are investigated
at that source, not recovered by clipping motion or fabricating contacts. Failure status and raw contact capacity counters are read before publishing
dynamics or collision events.
The shared sample-count and resource bounds above still apply, as does the 65,535 convex-instance dispatch limit. Eight distinct normal groups per leaf
are supported; additional groups fail explicitly.

Configuration requires a finite center, positive finite radius and spacing, and a valid material ID. Spacing must be at least
`16*float_epsilon*(max(abs(centre_x),abs(centre_y))+radius)`. There is no Z-domain cutoff.

Startup/import placement belongs to the application and must contain the actual physical surface, not just its center. A conservative sufficient test is
that every transformed physical sample's radial distance plus spacing is at most radius. Exact shape-specific checks may admit additional valid placements.
Restoring previously completed simulation states may preserve their explicitly validated solver overlap; that acceptance tolerance belongs to the application.
The DLL rejects native checkpoint capture and import whenever either world surface is configured: applications
must persist source configurations and body states explicitly.

## Validation

`CylindricalBoundaryDiscreteTests` covers fast interior translation/rotation, deep spinning contact geometry, high-speed outward response at several
timesteps, and an offset leaf whose full rotation has an interior endpoint. No intermediate-path contact or universal solver-convergence guarantee is claimed.
`CylindricalBoundaryFrictionTests` exercises sustained friction-driven rotation at five wall azimuths without a surface-speed rejection.

`CylindricalBoundaryTests` runs the actual GPU solver with a **1 cm maximum post-step physical-overlap gate**. At radius 4000 m, the Debug fixtures measured:

| Fixture | Observed maximum positive overlap |
| --- | ---: |
| 1 m sphere, 20 m/s radial approach, 1/240 s substeps | 6.104 mm |
| Transformed box/sphere compound under sustained radial acceleration | 1.758 mm |
| 0.6 m sphere, tangent sliding and initially -100 m/s vertical freefall | 1.017 mm |
| 1 m box with simultaneous terrain and wall support | None at recorded post-frame poses |

These are fixture measurements, not a universal bound for arbitrary geometry, force, solver settings, or initial overlap. The fast sphere is checked after
every substep; multi-substep fixtures are checked after each submitted frame. The independent extent oracle uses exact sphere radii and box corners, including
compound child transforms, rather than reusing collision samples. A 1 cm restored-state tolerance is supported for these tested settings; applications must
validate their actual body/force workload rather than infer a universal overlap tolerance.

The suite also checks off-axis normals/depth and materials, contacts well above a visible rim, all primitive sample types, articulation links, unchanged
sleeping support and meaningful collision wakes, removal, invalid configuration, pending mutation, domain rejection, and contact overflow.
Its density/cache regression retains **600 terrain samples at 0.16 m versus 5400 wall samples at 0.05 m** for a 1 m sphere, reuses unchanged plan storage,
without retaining previous-frame body geometry.

`BuoyancySamplerTests` covers box corner normals, face areas, balance and cell diagonals; sphere
geodesic coverage/area; triangle vertices, edge/interior coverage and first moments (including
slender/degenerate inputs); surface-only polytopes; invalid plans; analytic full/half-wet force and
torque; and agreement with the analytic displaced volume and lift.

`BuoyancyCompositeHostTests` executes actual GPU shaders. Its streaming parity test exceeds 32,768
samples and compares full/partial-wet, rotated boxes, spheres, polytopes, and a transformed mixed
box/sphere/triangle compound against the CPU oracle. Existing drag, impulse-limit, articulation,
overlap, wave-pressure, and floating-height regressions remain part of that class.
