# Procedural hulls and contained water

**December 2026.** The first geometry profile and consumer boundary are implemented below. The wider loft, moving-water and liquid dynamics design
is a proposal, not a shipped API.
The first consumer is [Petri's hull editor](https://github.com/psryland/petri/blob/main/docs/design/hulls.md), but a tank, bucket, ballast cell
or floating platform should not need an editor, game assets, a particular up axis or even a renderer.

## Implemented geometry (stages 1–2)

Petri uses the same compiler for each displayed shape. The editor owns rib identities, grip motion, attachment checks and acceptance.

**H2 geometry:** `pr/geometry/vessel_loft.h` takes matching right-half landmarks from keel to rim at increasing Y,
with nondecreasing X and Z within each section. `VesselLoft` mirrors these sections, triangulates between them and offsets each
station against the supporting planes of both neighbouring spans. A twisted strip can cost more timber than a planar one.
At either end a taper can narrow continuously to a vertical stem at zero width. The solid tip meets the shell where the half-width reaches twice
the stock thickness. The adjoining span must have room for this joint and its inboard end wall. The tip contributes collision
and mass but no cavity or water mask. A non-square stem joint scales its inner section towards the mouth centre to avoid crossed
offsets. The double-ended diamond proof checks signed skin volume, capacity and mask separation.
The outputs are exposed triangles, convex collision point sets, a `Reservoir` and convex masks. The optional preview omits the last two.
Each mask covers a cavity cell or the inner half of a material tetrahedron, including the cuts on diagonal edges of twisted strips.
Merge panel cells only when their boundary supports the whole union in both double and exported float coordinates. Level vertical-sided
stock is cut horizontally at the cargo floor to avoid twisted internal mitres. The engine rejects oversized compounds; do not simplify the skin.
`VesselLoftTests` covers an analytic box and V, signed skin volume, preview parity, 11 contact regions on the starter punt, invalid sections
and inner/outer triangle centres on a rising mixed-profile bow against float-rounded mask points. Petri's loose-cargo cases exercise
the same loft through the managed API. Mixed-profile cargo and moving water are separate from those level-floor proofs.

`Rylogic.Physics.Vessel` takes a flat array of `VesselPoint` coordinates in metres and the number of landmarks per section.
The native export includes a vertex count per primitive. Neither a fixed wall stride nor a vertex ordering for convex hulls is assumed.
Water masks do not account for motion between simulation samples.

**Rigid contact proof.** Box versus convex prism contacts retain the exact separating axis and penetration. Nearly parallel faces can share
support across their corners only when their combined height variation along the normal fits within the overlap. This prevents alternating
single-corner impulses without supporting a raised end. The bench drop covers both the prism on a box and loose box cargo on the prism.

The same 1 × 2 × 0.5 m **interior** tank in both APIs, with a 0.1 m floor and walls:

```cpp
using namespace pr::geometry;
auto tank = VesselLoft({{{0,-1.1,0},{0.6,-1.1,0},{0.6,-1.1,0.6}},{{0,1.1,0},{0.6,1.1,0},{0.6,1.1,0.6}}},0.1);
auto surface = std::vector<Reservoir::Triangle>{};
auto fill = tank.Cavity().Solve({0,0,1},0.2,1e-12,1e-12,&surface);
auto centre = fill.Centroid(); // optional local point (0,0,0.15), plane Z=0.20
```

```cs
using var tank = new Vessel([new(0,-1.1,0), new(0.6,-1.1,0), new(0.6,-1.1,0.6), new(0,1.1,0), new(0.6,1.1,0), new(0.6,1.1,0.6)], 3, 0.1);
var up = new Vector3d(0, 0, 1);
var fill = tank.Solve(up, 0.2, 1e-12, 1e-12);
var centre = fill.Centroid; // nullable local point
var points = new v4[tank.Section(up, fill.Height, Span<v4>.Empty)];
tank.Section(up, fill.Height, points);
```

`Below(normal, height)` measures a fixed local plane. `Solve(normal, volume, volume_tolerance, height_tolerance)` uses absolute tolerances in
m³ and m. Supply a unit double-precision normal. Inspect `Converged` and `Residual` (achieved minus requested volume). The empty/full levels
are the minimum/maximum projected cavity vertices; neither emits triangles. The virtual closure does not model spillage. `pr/geometry/reservoir.h`
also accepts caller-partitioned tetrahedra via `Reservoir::Add`; the caller guarantees disjoint interiors and a communicating reservoir.
Managed geometry arrays are copies. `Section` reports the required vertex count and never writes a short span. Dispose the native partition after use.
The C ABI is `Physics_Vessel*` in `pr/physics/physics-dll.h`, version `0x000E0003`; refresh `Rylogic.Native` and `Rylogic.Physics` together.
`Vessel.Preview` requests `include_water = 0`: the same offset checks, contact regions and exposed faces, without mask cells or
reservoir tetrahedra. Only the complete constructor exposes fill queries.
Focused examples and error cases: `VesselLoftTests` in `pr/geometry/unit_tests.h` and `TestVessel` in `Rylogic.Physics/src/Tests.cs`.

## What already exists

- `include/pr/physics/buoyancy/buoyancy_sampler.h` and `projects/rylogic/physics/src/buoyancy/gpu_water.hlsl` integrate pressure and drag on
  surface samples. Internal faces of compound shapes are culled. A zero-thickness triangle is not a displacement body.
- `include/pr/geometry/exclusion_volumes.h` and its shader counterpart describe spatial masks. `Engine::DynamicWaterExclusions`
  (`projects/rylogic/physics/src/integrator/engine.cpp`) replaces the moving world-space set separately from static exclusions.
  `Rylogic.Physics.Engine.SetDynamicWaterExclusions` exposes it to .NET. Set it between completed steps, not while a step is pending.
  It does not attach a volume to a body. `Engine.WaterHeights` samples the external field; it is not an interior liquid query.
- Excluding a point suppresses external water there, including pressure, not just visible pixels. A mask extending beyond the skin can remove lift.
  Conversely, an unmasked inside wall can cancel the pressure on the outside. A hole in the ocean shader alone does not make a boat float.

## Ownership and contracts

Keep three representations distinct: solid wall material, the cavity shielded from the external field, and the liquid carried inside it.
Changing a fill level never scales the exclusion. Several cavities can belong to one body; several bodies can share one immutable shape.

| Proposed capability | Responsibility | Not responsible for |
|---|---|---|
| Geometry: section loft | Ordered profiles to inner/outer skin, rim, ends, wall cells, cavity cells, openings and conservative mask cells | Input gestures, materials, physics objects |
| Geometry: plane section and fill | Any valid disjoint-interior tetrahedral partition to volume, first moment and optional section triangles | Gravity, clocks, water shaders |
| Physics: contained liquid | Level, centroid, external-field coupling and load; later exchange through openings | Rendering, game damage, resource costs |
| View3D | Draw the external surface with exclusions and a bounded internal surface from published state | Choosing the volume or driving physics |

Implement the numerical kernels once in native code. Expose the operations required by managed clients through the existing native DLL and
`Rylogic.Physics` conventions; do not require a live engine for pure geometry. Reuse existing vectors, rigid transforms, material and exclusion
descriptors. Native owns compiled immutable storage behind a disposable managed handle; copy results to caller-owned spans, report required counts
before writing variable output, and retain no references to borrowed buffers. Permit concurrent readers with separate scratch storage.
Do not expose pointers into a running solver or allocate a managed object per tetrahedron per frame.

**Units and spaces.** Metres, seconds, kilograms, cubic metres, SI forces; local geometry and a rigid local-to-world pose. No scale in a pose.
Use a unit plane normal pointing out of the liquid; below means `dot(n, p) <= h`. Gravity, exterior field frame, density, opening coefficients,
accuracy requirements and operating envelope come from the caller. Use double precision for integrated quantities and work near the local origin.
Reject non-finite, unordered, intersecting, inverted or inconsistent input at construction with a section/cell diagnostic. Reject out-of-domain
queries rather than silently repairing input. Publish genuine backend limits separately from application budgets.

## Geometry built once per design

1. Accept explicit ordered cross-section contours in parallel planes along a local length axis. A convenience profile can sample a half-width,
   bottom, rim, flare and bottom shape, then mirror it. Explicit profiles allow other applications to skip this convention. Match corresponding
   landmarks (keel, chines, rim) across sections. Keep sharp corners where requested. Use bounded interpolation; validate sampled spans, not just ribs.
2. Treat thickness as the minimum perpendicular separation, including the floor and end walls. Permit extra material at twisting joins
   where adjacent faces cannot share an exact mitre. Reject a collapsed offset, crossing spans, or a wall
   too thin for the selected collision approximation. Handle a pointed end with a dedicated terminal fan or use a finite end section; never emit
   coincident rings of zero-area faces. A closed pontoon has a real top; an open bowl has just a connecting rim, not a collision lid.
3. Split strips into consistent triangular faces. Build non-overlapping volumetric wedges/tetrahedra for the shell and merge to convex pieces only
   where this preserves the boundary. Check signed volume and manifold winding. Sum **material** volume for mass and inertia, not the envelope
   or a sum of overlapping proxies. Preserve the part-to-body transform when the solver recentres the mass frame.
4. Close the cavity numerically across its mouth with marked virtual faces. Partition it into positive tetrahedra using shared face diagonals.
   Virtual faces define finite integration capacity, not a deck, pressure surface or physical barrier. Keep the actual opening boundary for spilling.
   A non-planar rim needs a consistent triangulation. Keep a closed lid distinct from an opening in metadata.
5. Build water-only convex masks spanning the cavity, with their sides and bottom ending **inside the wall thickness**. Masks may overlap;
   integration cells must not. A convex hull over a whole curved boat can cut across its concavities. Subdivide or reject if containment fails.
   Verify coverage against the actual inner and outer collision samples and rendered skin, including joins, end caps and the waterline at the rim.
   Do not hide water between two pontoons. Do not use a filled convex collision hull: cargo must reach the floor.

## Fill query

For a world pose `p_world = R p_local + t`, transform a world plane with `n_local = transpose(R) n_world` and
`h_local = h_world - dot(n_world, t)`. In still gravity `n_world = -gravity / |gravity|`. A zero-gravity application must supply a direction.

Clip each cavity tetrahedron against the plane. Add uncut cells directly; split partial cells into positive tetrahedra and sum
`volume = abs(det(b-a,c-a,d-a))/6` and `first_moment = volume * (a+b+c+d)/4`. Use common edge intersections and a consistent rule for
vertices on the plane. Compute the centroid once from total moment/volume. Return **empty** with no centroid or surface at zero; at capacity
return the full moment and no internal free surface. Keep the mouth visible to exterior rendering when flooded.

To invert volume, bracket by the minimum and maximum projected vertices and bisect the monotone volume function. Stop to the requested volume
or height tolerance, report achieved residual and flag non-convergence. Define a deterministic tie on flat intervals. Cache full-cell moments and
projected bounds for the query. Only on the final plane emit clipped triangles/quads with consistent winding, eliminating duplicate coplanar faces.
This produces multiple surface patches without filling gaps between them. Never draw a convex outline around all intersections.

**Physical domain:** one volume and level assume a vented, communicating reservoir in quasi-static equilibrium. Two disconnected pools do not
magically equalise; split them into reservoirs and model a connection. For an open vessel the lowest rim projection gives the onset of spill.
The integration cap is not permission to retain water above the low rim indefinitely. Inversion, air locks and submerged mouths need an explicit
exchange policy. Surface triangulation is optional and must not affect the numerical result.

## Calling example: an open rectangular tank

For an interior 2 m long, 1 m wide and 0.5 m deep, local floor at zero, supply the closed interior cells and an open rim. Capacity is 1 m³.
With 0.20 m³ of fresh water at 1000 kg/m³, level is 0.10 m, centroid is 0.05 m above the floor at plan centre, and weight is 1962 N at 9.81 m/s².
Rotating the tank moves the centroid towards the low side, not the level with the floor. The following is pseudocode:

```text
build: compile sections once; attach wall pieces to the assembly; keep cavity-to-body pose
step:  for each compartment at its current physical pose:
           transform world up to cavity space
           solve stored volume for plane and centroid
           if nonempty, apply density * volume * gravity at the world centroid
           collect exterior masks for the entire scene
       submit moving masks together; step the engine with all other forces
       publish completed body poses and volumes together
draw:  transform masks with the displayed poses; clip only the outside water
       solve the displayed plane from the same volume and pose; draw its bounded section
```

For a force API accepting a lever arm, use `centroid_world - body_com_world`, not the part origin or the absolute position. Apply the force once
per integration interval, not once per draw or as an additional impulse each substep. Wake on a changed load. This first model gives static trim and
the destabilising free-surface effect but not liquid inertia, momentum transfer or buoyancy of cargo in the internal pool. Do not also add internal
hydrostatic pressure or increase body mass for the same liquid.

**Moving masks:** aggregate all owners before replacing the set, clear removed volumes, and keep the static set untouched. World-space replacement
alone can lag during substeps. Compare the maximum motion of a boundary point (translation plus rotation) with the smaller inner/outer clearance,
including solver correction and sample footprint. Test both fast rolls and impacts. If registration cannot be guaranteed, resolve body-local masks
from the actual integrator pose on each CPU/GPU water evaluation, including broad-phase bounds; do not expand the masks through the outside wall.
Never read back GPU state per sample. Other bodies inside must also see the exclusion. Physics and drawing use their respective matching poses.

## Follow-on implementations

- **Overtopping and draining.** At a common simulation time sample the *unmasked* exterior along rim segments. Split where wetness changes.
  For local crest height `c`, use nonnegative heads `a=max(outside-c,0)`, `b=max(inside-c,0)`. A useful approximate signed rate into the
  vessel is `C * segment_length * sqrt(2*g) * (a^1.5 - b^1.5)`, with `g` the gravity magnitude and `C` a calibrated weir coefficient.
  This is not a submerged-weir solver. Integrate adaptively near equilibrium, re-solving levels. Allow outgoing spills into air and track outflow.
- **Breaches, pumps and bulkheads.** At an aperture compute the difference of positive depths above the hole, not the difference of unclipped
  levels. For equal densities use `Cd * area * sign(delta) * sqrt(2*g*abs(delta))`. Split large openings vertically. Repair removes the opening,
  not existing liquid. A pump requests a directed volume per second. Bulkheads create separate cells, masks and volumes; a connecting port transfers
  one identical amount out of one and into the other. Limit competing transfers together by source contents and destination capacity before committing.
  Account for every external exchange, overflow and pump. No negative volumes, discarded excess or oscillation through equal levels.
- **Swamping.** A wet rim is not a switch. Maintain partial filling until the cavity communicates freely and equilibrates with the outside.
  For a completely submerged, vented, fully exchanged cavity, switch atomically from masking plus carried weight to unmasked shell pressure,
  no internal surface and no carried load. Check force and torque continuity against displaced shell volume. On emergence reconstruct the retained
  volume from the intersected exterior before reinstating masking and load. Use distinct entry/exit criteria to prevent chatter. Partial submersion,
  inversion with trapped air and capsized recovery require an opening-aware model; never unmask a sealed float merely because it rolls over.
- **Better dynamics.** A damped plane normal can tend towards the opposite of gravity minus vessel acceleration, with a caller-specified response
  and explicit treatment of near-zero effective gravity. Re-solve the offset at constant volume. A visual-only ripple must not drive transfer.
  For physical inertia integrate second moments, update composite mass, centre and inertia, reconcile incoming/outgoing momentum, constraints and
  sleep, and retire the separate weight force. Alternatively resolve interior pressure and reaction forces, not both. Submerged cargo requires
  subtracting occupied volume and applying equal and opposite interaction loads.

## Delivery and proof

The first profile is an open, flat-bottomed symmetric vessel with vertical sides, linear half-width spans and finite ends.
Use perpendicular plane offsets and mitred corners; reject invalid offsets. The first playable consumer needs signed rim exchange
alongside stage 4, but not complete swamping, inversion or recovery.

1. **Geometry first.** Implement and test plane clipping/inversion independently, then loft, shell and mask generation. Compare boxes, wedges,
   tilted cells, shared faces, empty/full, partition invariance, rigid transforms and invalid offsets. Check symmetry and volume conservation.
2. **Consumer boundary.** Deliver native and managed examples of the tank above, including lifetime, error and buffer-size cases. Exercise
   native/managed parity and package the same revision of native headers, DLLs and wrappers. No game-specific presets in the shared API.
3. **Moving dry hull.** Prove existing exclusion registration or add substep-local tracking before claiming moving support. Compare sampled
   pressure with analytic displacement, verify dry cargo space and exterior wetness, multiple moving hulls, static zones, sleeping and removal.
   Provide an exterior-mask rendering example plus a separate interior surface; no renderer dependency in the solver.
4. **Prescribed volume.** Demonstrate the tank and an asymmetric load, dry and partially full, including opposite rolls and different fixed step sizes.
   Measure CPU cost, scratch growth, GPU upload and wake churn against cell and hull counts. This is the first consumer release boundary.
5. **Exchange and extensions.** Deliver signed rim flow before unrestricted open-water use. Test equal heads, reversal, drain ashore, full immersion,
   refloat and mass accounting. Add ports, compartments, pumps, sealed cells and slosh independently, each with a runnable example and explicit limits.
   Publish actual signatures and upgrade notes alongside the examples when each capability ships.
