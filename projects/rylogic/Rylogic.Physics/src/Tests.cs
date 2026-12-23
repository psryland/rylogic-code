#if PR_UNITTESTS
using System;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using Rylogic.Maths;
using Rylogic.UnitTests;

namespace Rylogic.Physics;

/// <summary>Exercise independent geometry without a runtime, engine or GPU.</summary>
[TestFixture]
public sealed class TestVessel
{
	/// <summary>Both sharp ends have a single vertical edge shared by the two sides.</summary>
	[Test]
	public void SharpStemFan()
	{
		// Raised landmarks on the centre line must not split the stem into alternating triangles.
		VesselPoint[] ribs = [
			new(0,-1,0), new(0,-1,0.12), new(0,-1,0.24), new(0,-1,0.6),
			new(0,0,0), new(0.3,0,0.12), new(0.6,0,0.24), new(0.6,0,0.6),
			new(0,1,0), new(0,1,0.12), new(0,1,0.24), new(0,1,0.6),
		];
		using var hull = new Vessel(ribs, 4, 0.04);
		foreach (var y in new[] { -1, 1 })
		{
			// No collision or display vertex may introduce a crease between the two endpoints.
			var stem = hull.Faces.Concat(hull.Walls).SelectMany(face => face).Where(p => p.y == y);
			Assert.True(stem.All(p => p.x == 0 && (p.z == 0 || p.z == 0.6f)));
			Assert.Equal(2, hull.Faces.Count(face => face.Count(p => p.y == y) == 2));
		}
	}

	/// <summary>The native geometry export sizes the entire buffer before writing the first primitive.</summary>
	[Test]
	public unsafe void NativeGeometryBuffer()
	{
		// Exercise the raw entry points without opening a Physics context.
		Native.EnsureLoaded();
		var ribs = stackalloc VesselPoint[] { new(0,-1.1,0), new(0.6,-1.1,0), new(0.6,-1.1,0.6), new(0,1.1,0), new(0.6,1.1,0), new(0.6,1.1,0.6) };
		Native.Check(Native.Physics_VesselCreate(ribs, 6, 3, 0.1, 1, out var handle, out var info));
		using (handle)
		{
			// The size is reported in vertices, not bytes or primitive counts.
			Assert.Equal(EStatus.BufferTooSmall, Native.Physics_VesselCopy(handle, null, 0, null, 0, out var required));
			Assert.Equal(info.m_vertices, required);
			var sizes = new int[info.m_walls + info.m_faces + info.m_masks];
			var points = new v4[required];
			fixed (int* lengths = sizes)
			fixed (v4* ptr = points)
			{
				// A short buffer cannot contain a valid prefix mistaken for the complete hull.
				Assert.Equal(EStatus.BufferTooSmall, Native.Physics_VesselCopy(handle, ptr, required - 1, lengths, sizes.Length, out var count));
				Assert.Equal(EStatus.BufferTooSmall, Native.Physics_VesselCopy(handle, ptr, required, lengths, sizes.Length - 1, out count));
				Assert.Equal(required, count);
				Assert.True(points.All(p => p.w == 0));
				Native.Check(Native.Physics_VesselCopy(handle, ptr, required, lengths, sizes.Length, out count));
				Assert.Equal(required, sizes.Sum());
				Assert.True(points.All(p => p.w == 1));
			}
		}
	}

	/// <summary>Match the native analytic tank and tilted wedge, including caller-owned geometry.</summary>
	[Test]
	public void TankAndTilt()
	{
		// Include a centre rib to test the shared transverse face.
		var ribs = TankSections();
		using var tank = new Vessel(ribs, 3, 0.1);
		Assert.True(Math.Abs(tank.MaterialVolume - 0.584) < 1e-13);
		Assert.True(Math.Abs(tank.Capacity - 1) < 1e-13);
		Assert.True(tank.Walls.Length == 8 && tank.Walls.All(p => p.Length == 8 && p[0].z < p[4].z));
		Assert.True(tank.Faces.Length > 0 && tank.Faces.All(p => p.Length == 3 && p.All(v => v.w == 1)));
		Assert.True(tank.Masks.SelectMany(p => p).Min(p => p.z) == 0.05f);

		// Mutating both the input and a snapshot must not alter the immutable partition.
		ribs[0] = default;
		tank.Walls[0][0] = default;
		var up = new Vector3d(0, 0, 1);
		var fill = tank.Solve(up, 0.2, 1e-13, 0);
		Assert.True(fill.Converged && Math.Abs(fill.Residual) <= 1e-13);
		Assert.True(Math.Abs(fill.Height - 0.2) < 1e-12 && Math.Abs(fill.Centroid!.Value.z - 0.15) < 1e-12);
		Assert.True(tank.Below(up, 0.1).Centroid == null);
		Assert.True(Math.Abs(tank.Below(up, 0.6).FirstMoment.z - 0.35) < 1e-13);

		// Half-full at this angle is a triangular wedge.
		var tilted = tank.Solve(new Vector3d(1 / Math.Sqrt(5), 0, 2 / Math.Sqrt(5)), 0.5, 1e-13, 0);
		Assert.True(Math.Abs(tilted.Centroid!.Value.x + 1.0 / 6) < 1e-12);
	}

	/// <summary>Three transverse sections of a tank with a one cubic metre cavity.</summary>
	internal static VesselPoint[] TankSections()
	{
		// Split the volume at Y=0 to exercise a cut coincident with an internal partition.
		return new[] { -1.1, 0.0, 1.1 }.SelectMany(y => new VesselPoint[] { new(0,y,0), new(0.6,y,0), new(0.6,y,0.6) }).ToArray();
	}

	/// <summary>Queries report required counts before writing and reject invalid geometry or lifetimes.</summary>
	[Test]
	public void BuffersAndOwnership()
	{
		// Each half of the shared face contributes two triangles.
		var ribs = TankSections();
		using var tank = new Vessel(ribs, 3, 0.1);
		var normal = new Vector3d(0, 1, 0);
		var count = tank.Section(normal, 0, Span<v4>.Empty);
		Assert.Equal(12, count);
		var points = new v4[count];
		Assert.Equal(count, tank.Section(normal, 0, points.AsSpan(0, count - 1)));
		Assert.True(points.All(p => p.w == 0));
		Assert.Equal(count, tank.Section(normal, 0, points));
		Assert.True(points.All(p => p.w == 1 && p.y == 0));
		Assert.Equal(0, tank.Section(normal, 2, Span<v4>.Empty));

		// Invalid offsets and out-of-domain queries are caller errors, not engine errors.
		Assert.Throws<ArgumentException>(() => new Vessel(ribs, 3, 0.6));
		Assert.Throws<ArgumentException>(() => tank.Solve(normal, -0.1, 0, 0));
		Assert.Throws<ArgumentException>(() => tank.Below(default, 0));
		tank.Dispose();
		Assert.Throws<ObjectDisposedException>(() => tank.Below(normal, 0));
	}
}

/// <summary>Exchange between still exterior water and the one cubic metre tank cavity of TestVessel, whose lip is the rectangle x=±0.5, y=±1 at z=0.6.</summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // Shares the process-wide native physics context, which TestPhysics expects to own alone.
public sealed class TestVesselWater
{
	private const double Gravity = 9.81;
	private const double Coefficient = 0.6;
	private const double VolumeTolerance = 1e-10;
	private const double HeightTolerance = 1e-12;

	/// <summary>Water above the whole lip fills an empty tank at the free-overflow rate, and the tank keeps that water once lifted clear.</summary>
	[Test]
	public void InflowAndRetentionAfterLifting()
	{
		// Submerge the upright lip by 0.2 m.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetWater(new WaterConfiguration(0.8));
		using var tank = new Vessel(TankSections(), 3, 0.1);
		var water = new VesselWater(tank, Lip(), 0.25);

		// The 6 m lip has a uniform head, and an empty tank has no discharge.
		var dt = 0.01;
		var fill = water.Advance(engine, m4x4.Identity, 0, dt, Gravity, Coefficient, VolumeTolerance, HeightTolerance, double.PositiveInfinity);
		var expected = dt * Coefficient * Math.Sqrt(2 * Gravity) * 6 * Math.Pow(0.2, 1.5);
		Assert.True(Math.Abs(water.Volume - expected) < 1e-6 * expected);
		Assert.True(fill.Volume > 0);

		// Lifting the rim out of the water leaves the upright fill below the lip, so nothing drains.
		var held = water.Volume;
		water.Advance(engine, m4x4.Translation(0, 0, 10), dt, 100, Gravity, Coefficient, VolumeTolerance, HeightTolerance, double.PositiveInfinity);
		Assert.Equal(held, water.Volume);
	}

	/// <summary>A tilted, lifted tank drains in one large step only down to its lowest lip, keeping the water below it.</summary>
	[Test]
	public void TiltedDrainageStopsAtLowestLip()
	{
		// Half full spills once the tilt exceeds atan(0.5), so 0.6 rad spills through the +X lip, far above the water.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetWater(new WaterConfiguration(0));
		using var tank = new Vessel(TankSections(), 3, 0.1);
		var water = new VesselWater(tank, Lip(), 0.25, 0.5);
		var angle = 0.6;
		var pose = m4x4.Transform(v4.YAxis, (float)angle, new v4(0, 0, 10, 1));
		var lowest = 0.6 * Math.Cos(angle) - 0.5 * Math.Sin(angle);

		// A step far longer than the drain time must not empty the tank.
		var fill = water.Advance(engine, pose, 0, 100, Gravity, Coefficient, VolumeTolerance, HeightTolerance, double.PositiveInfinity);
		Assert.True(water.Volume > 0 && water.Volume < 0.5);
		Assert.True(Math.Abs(fill.Height - lowest) < 1e-6);
	}

	/// <summary>A large inflow step through a partly submerged tilted lip stops where the interior level meets the exterior level.</summary>
	[Test]
	public void LargeInflowStepStopsAtEqualLevel()
	{
		// The +X lip dips 0.19 m below the water while the -X lip stays dry, so the tank cannot fill to capacity.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetWater(new WaterConfiguration(0));
		using var tank = new Vessel(TankSections(), 3, 0.1);
		var water = new VesselWater(tank, Lip(), 0.25);
		var pose = m4x4.Transform(v4.YAxis, 0.6f, new v4(0, 0, -0.4f, 1));

		// Exterior water stands 0.4 m above the vessel origin along local up.
		var fill = water.Advance(engine, pose, 0, 100, Gravity, Coefficient, VolumeTolerance, HeightTolerance, double.PositiveInfinity);
		Assert.True(water.Volume > 0 && water.Volume < tank.Capacity);
		Assert.True(fill.Height <= 0.4 + 1e-6 && fill.Height > 0.4 - 1e-6);
	}

	/// <summary>The tank cavity lip as a closed circuit.</summary>
	private static v4[] Lip()
	{
		// Corners only. The water subdivides the edges.
		return [new v4(0.5f, -1, 0.6f, 1), new v4(0.5f, 1, 0.6f, 1), new v4(-0.5f, 1, 0.6f, 1), new v4(-0.5f, -1, 0.6f, 1)];
	}

	/// <summary>Same tank as TestVessel.</summary>
	private static VesselPoint[] TankSections()
	{
		// Share the tested geometry rather than a copy.
		return TestVessel.TankSections();
	}
}

/// <summary>Validates managed/native layouts, ownership, stepping, and restart behavior.</summary>
[TestFixture]
public sealed class TestPhysics
{
	/// <summary>A refused final-context release leaves the managed runtime usable for explicit cleanup and retry.</summary>
	[Test]
	public unsafe void RefusedShutdownRetainsContextForRetry()
	{
		// Native callers can own engines that are not in this managed runtime's tracking set.
		using var runtime = new Physics();
		var native_context = Native.Physics_Initialise(default);
		ulong native_engine;
		try
		{
			// A second native caller contributes an engine, then relinquishes its own initialization token.
			Native.Check(Native.Physics_EngineCreate(native_context, null, IntPtr.Zero, out native_engine));
		}
		finally
		{
			// The managed runtime is now the last context-token owner.
			Native.Check(Native.Physics_Shutdown(native_context));
		}
		try
		{
			// The failed close must not invalidate the context token or collect a live native caller's engine.
			Assert.False(runtime.TryDispose(0));
			Assert.Equal(0U, runtime.CollectAbandoned(0));
			var managed_engine = runtime.CreateEngine();
			Assert.False(managed_engine.IsDisposed);
			Native.Check(Native.Physics_EngineDestroy(native_engine, uint.MaxValue));
			native_engine = 0;

			// Retrying closes the managed child and releases the same runtime token successfully.
			Assert.True(runtime.TryDispose(-1));
			Assert.True(managed_engine.IsDisposed);
			Assert.True(runtime.TryDispose(0));
		}
		finally
		{
			// Do not leave an untracked native engine behind when an assertion fails.
			if (native_engine != 0)
				Native.Check(Native.Physics_EngineDestroy(native_engine, uint.MaxValue));
		}
	}

	/// <summary>Invalid close budgets preserve ownership; successful parent closure invalidates every owned wrapper.</summary>
	[Test]
	public void RetryableDisposePreservesOwnershipUntilSuccess()
	{
		// Build real engine ownership rather than testing only HRESULT conversion.
		using var runtime = new Physics();
		var engine = runtime.CreateEngine();
		var shape = engine.CreateSphere(0.5f);
		Assert.Throws<ArgumentOutOfRangeException>(() => runtime.TryDispose(-2));
		Assert.Throws<ArgumentOutOfRangeException>(() => engine.TryDispose(-2));
		Assert.False(engine.IsDisposed);
		Assert.False(shape.IsDisposed);

		// Completion, not the start of disposal, ends all managed identities.
		Assert.True(engine.TryDispose(-1));
		Assert.True(engine.IsDisposed);
		Assert.True(shape.IsDisposed);
		Assert.True(engine.TryDispose(0));
		Assert.True(runtime.TryDispose(0));
	}

	/// <summary>Keep managed blittable records aligned with the ABI-reported native sizes.</summary>
	[Test]
	public unsafe void Layouts()
	{
		Native.EnsureLoaded();
		Assert.Equal(Native.ApiVersion, Native.Physics_ApiVersion());
		Assert.Equal(8, Marshal.SizeOf<NativeHeader>());
		Assert.Equal(8, sizeof(ShapeHandle));
		Assert.Equal(8, sizeof(BodyHandle));
		Assert.Equal(8, sizeof(ArticulationHandle));
		Assert.Equal(8, sizeof(PersistentConstraintHandle));
		Assert.Equal(32, sizeof(SpatialVector));
		Assert.Equal(48, sizeof(BodyInertia));
		AssertNativeSize(1, Marshal.SizeOf<Native.EngineConfig>());
		AssertNativeSize(2, Marshal.SizeOf<Native.ShapeCommon>());
		AssertNativeSize(3, Marshal.SizeOf<Native.SphereShape>());
		AssertNativeSize(4, Marshal.SizeOf<Native.BoxShape>());
		AssertNativeSize(5, Marshal.SizeOf<Native.LineShape>());
		AssertNativeSize(6, Marshal.SizeOf<Native.TriangleShape>());
		AssertNativeSize(7, Marshal.SizeOf<Native.BodyDesc>());
		AssertNativeSize(8, Marshal.SizeOf<Native.BodyState>());
		AssertNativeSize(9, sizeof(BodyCommand));
		AssertNativeSize(10, sizeof(BodySnapshot));
		AssertNativeSize(11, sizeof(PhysicsEvent));
		AssertNativeSize(12, sizeof(Diagnostics));
		AssertNativeSize(13, Marshal.SizeOf<Native.MaterialValue>());
		AssertNativeSize(14, Marshal.SizeOf<Native.ArticulationDesc>());
		AssertNativeSize(15, Marshal.SizeOf<Native.ArticulationLink>());
		AssertNativeSize(16, sizeof(Native.ArticulationJoint));
		AssertNativeSize(17, Marshal.SizeOf<Native.ArticulationState>());
		AssertNativeSize(18, Marshal.SizeOf<Native.ArticulationLinkState>());
		AssertNativeSize(19, Marshal.SizeOf<Native.D6Constraint>());
		AssertNativeSize(20, Marshal.SizeOf<TerrainConfiguration>());
		AssertNativeSize(21, Marshal.SizeOf<CylindricalBoundaryConfiguration>());
		AssertNativeSize(22, Marshal.SizeOf<Native.WaterDesc>());
		AssertNativeSize(23, Marshal.SizeOf<Native.WaterBathymetryDesc>());
		AssertNativeSize(27, Marshal.SizeOf<Native.WindSeaDesc>());
		AssertNativeSize(28, Marshal.SizeOf<Native.CylinderShape>());
		AssertNativeSize(29, Marshal.SizeOf<TerrainDecal>());
		AssertNativeSize(30, Marshal.SizeOf<Native.ExclusionVolumeDesc>());
		Assert.Equal(112, Marshal.OffsetOf<Native.ExclusionVolumeDesc>(nameof(Native.ExclusionVolumeDesc.m_hull_points)).ToInt32());
		Assert.Equal(WaterFieldElement.SizeInBytes, sizeof(WaterFieldElement));
		Assert.Equal(8, Marshal.OffsetOf<Native.WaterDesc>(nameof(Native.WaterDesc.m_level)).ToInt32());
		Assert.Equal(20, Marshal.OffsetOf<Native.WaterDesc>(nameof(Native.WaterDesc.m_gravity)).ToInt32());
		Assert.Equal(88, Marshal.OffsetOf<Native.WaterDesc>(nameof(Native.WaterDesc.m_elements)).ToInt32());
		Assert.Equal(40, Marshal.OffsetOf<Native.WaterBathymetryDesc>(nameof(Native.WaterBathymetryDesc.m_heights)).ToInt32());
		Assert.Equal(48, Marshal.OffsetOf<Native.WindSeaDesc>(nameof(Native.WindSeaDesc.m_table)).ToInt32());
		Assert.Equal(8, Marshal.OffsetOf<CylindricalBoundaryConfiguration>(nameof(CylindricalBoundaryConfiguration.m_centre)).ToInt32());
		Assert.Equal(32, Marshal.OffsetOf<CylindricalBoundaryConfiguration>(nameof(CylindricalBoundaryConfiguration.m_material_id)).ToInt32());
		Assert.Equal(36, Marshal.OffsetOf<CylindricalBoundaryConfiguration>(nameof(CylindricalBoundaryConfiguration.m_surface)).ToInt32());
	}

	/// <summary>The cylindrical boundary has a stable ABI, independent lifetime, and explicit checkpoint and mutation guards.</summary>
	[Test]
	public void CylindricalBoundary()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		var checkpoint = new byte[engine.CheckpointSize()];
		engine.WriteCheckpoint(checkpoint);
		engine.SetCylindricalBoundary(new CylindricalBoundaryConfiguration(new Vector2d(0, 0), 4000));
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetCylindricalBoundary(new CylindricalBoundaryConfiguration(new Vector2d(0, 0), double.NaN)));
		ExpectStatus(EStatus.InvalidArgument, () => engine.ReadCheckpoint(checkpoint));
		using var shape = engine.CreateSphere(0.3f);
		using var body = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(3999.65f, 0, 1000), MassOrDensity = 1 });
		engine.BeginStep(1f / 240);
		ExpectStatus(EStatus.StepPending, () => engine.SetCylindricalBoundary(null));
		engine.CompleteStep();
		ExpectStatus(EStatus.InvalidArgument, () => engine.CheckpointSize());

		// Clearing unrelated terrain must not disable the independent wall or its checkpoint guard.
		engine.SetTerrain(null);
		ExpectStatus(EStatus.InvalidArgument, () => engine.CheckpointSize());
		engine.SetCylindricalBoundary(null);
		Assert.True(engine.CheckpointSize() > 0);
	}

	/// <summary>Water floats a light body at its analytic draft, rejects invalid and pending changes, and keeps checkpoints available.</summary>
	[Test]
	public void Water()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWater(new WaterConfiguration(0, density: 0)));
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWater(new WaterConfiguration(0, gravity: 0)));
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWater(new WaterConfiguration(double.NaN)));
		ExpectStatus(EStatus.InvalidArgument, () => engine.WaterHeights(0, new Vector2d[1], new double[1]));
		engine.SetWater(new WaterConfiguration(2, linear_drag_time_constant: 0.5f));

		// Still water reports its level everywhere.
		var still = new double[1];
		engine.WaterHeights(5, new[] { new Vector2d(13, -7) }, still);
		Assert.Equal(2.0, still[0]);

		// A sphere of half the water's density floats with its centre on the surface.
		using var shape = engine.CreateSphere(0.5f);
		using var body = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(0, 0, 2.4f), Gravity = v4.Zero, MassMode = EMassMode.Density, MassOrDensity = 500 });
		var commands = new[] { BodyCommand.SetGravity(body.Handle, new v4(0, 0, -9.81f, 0)) };
		engine.BeginStep(1f / 60, commands: commands);
		ExpectStatus(EStatus.StepPending, () => engine.SetWater(null));
		engine.CompleteStep();
		for (var step = 0; step != 600; ++step)
			engine.Step(1f / 60, commands: commands);

		// Require the analytic draft within a small settling tolerance.
		var height = body.GetState().m_object_to_world.pos.z;
		if (Math.Abs(height - 2.0f) > 0.02f || float.IsNaN(height))
			throw new Exception($"Water sphere did not float at its draft: height={height}, velocity={body.GetState().m_velocity.m_linear}");

		// Water is environment configuration, so body checkpoints remain available.
		Assert.True(engine.CheckpointSize() > 0);

		// Removing the water restores free fall.
		engine.SetWater(null);
		for (var step = 0; step != 60; ++step)
			engine.Step(1f / 60, commands: commands);

		Assert.True(body.GetState().m_object_to_world.pos.z < 0);
	}

	/// <summary>Water exclusion volumes marshal with hull points, answer point queries, remove buoyancy inside them, and reject invalid or pending changes.</summary>
	[Test]
	public void WaterExclusions()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();

		// Exclusions are independent of water: queries work without water, but wet queries need it.
		var cube = new[] { new Vector3d(-1, -1, -1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(1, 1, -1), new Vector3d(-1, -1, 1), new Vector3d(1, -1, 1), new Vector3d(-1, 1, 1), new Vector3d(1, 1, 1) };
		var volumes = new[]
		{
			ExclusionVolume.Box((uint)EExclusionMask.Water, new Vector3d(0, 0, 0), Quat.Identity, new Vector3d(2, 2, 100)),
			ExclusionVolume.ConvexHull((uint)EExclusionMask.Both, new Vector3d(20, 0, 0), Quat.Identity, cube),
			ExclusionVolume.Sphere((uint)EExclusionMask.Terrain, new Vector3d(40, 0, 0), 5),
		};
		engine.SetWaterExclusions(volumes);
		var points = new[] { new Vector3d(1.5, 0, -1), new Vector3d(20.9, 0.9, 0), new Vector3d(40, 0, 0), new Vector3d(10, 0, -1) };
		var excluded = new bool[points.Length];
		engine.WaterExcluded(points, excluded);
		Assert.Equal(new[] { true, true, false, false }, excluded);
		ExpectStatus(EStatus.InvalidArgument, () => engine.WaterWet(0, points, new bool[points.Length]));

		// Dynamic volumes add to the static set and are replaced on their own.
		engine.SetDynamicWaterExclusions(new[] { ExclusionVolume.Capsule((uint)EExclusionMask.Water, new Vector3d(10, 0, 0), Quat.Identity, 0.5, 2) });
		engine.WaterExcluded(points, excluded);
		Assert.Equal(new[] { true, true, false, true }, excluded);
		engine.SetDynamicWaterExclusions(Array.Empty<ExclusionVolume>());

		// Wet points are below the surface and outside every volume.
		engine.SetWater(new WaterConfiguration(2, linear_drag_time_constant: 0.5f));
		var wet = new bool[points.Length];
		engine.WaterWet(0, points, wet);
		Assert.Equal(new[] { false, false, true, true }, wet);

		// Invalid volumes are rejected and keep the current set.
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWaterExclusions(new[] { ExclusionVolume.Sphere((uint)EExclusionMask.Water, new Vector3d(0, 0, 0), -1) }));
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWaterExclusions(new[] { ExclusionVolume.ConvexHull((uint)EExclusionMask.Water, new Vector3d(0, 0, 0), Quat.Identity, cube.AsSpan(0, 2)) }));
		engine.WaterExcluded(points, excluded);
		Assert.True(excluded[0]);
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetTerrainExclusions(volumes));

		// Physics defines only the terrain and water bits, so a zero mask or any other bit is rejected.
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWaterExclusions(new[] { ExclusionVolume.Sphere(0, new Vector3d(0, 0, 0), 1) }));
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWaterExclusions(new[] { ExclusionVolume.Sphere((uint)EExclusionMask.Water | 4, new Vector3d(0, 0, 0), 1) }));

		// A light sphere inside the box exclusion has no buoyancy and sinks, where it would float at the surface outside it.
		using var shape = engine.CreateSphere(0.5f);
		using var body = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(0, 0, 2.4f), Gravity = v4.Zero, MassMode = EMassMode.Density, MassOrDensity = 500 });
		var commands = new[] { BodyCommand.SetGravity(body.Handle, new v4(0, 0, -9.81f, 0)) };
		engine.BeginStep(1f / 60, commands: commands);
		ExpectStatus(EStatus.StepPending, () => engine.SetDynamicWaterExclusions(volumes));
		engine.CompleteStep();
		for (var step = 0; step != 120; ++step)
			engine.Step(1f / 60, commands: commands);

		Assert.True(body.GetState().m_object_to_world.pos.z < -2);
	}

	/// <summary>A local pocket shelters a separate body until its owner changes or disappears.</summary>
	[Test]
	public void BodyWaterPocket()
	{
		// Offset the pocket from its owner so collision cannot support the floating sphere.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetWater(new WaterConfiguration(0));
		using var sphere = engine.CreateSphere(0.2f);
		using var cargo = engine.CreateBody(sphere, new BodyOptions { ObjectToWorld = m4x4.Translation(0, 0, -1), MassOrDensity = 250 });
		var points = new[] { new Vector3d(0, 0, -1), new Vector3d(1, 0, -1) };
		var excluded = new bool[points.Length];
		using (var owner = engine.CreateBody(sphere, new BodyOptions { MotionType = EMotionType.Static, ObjectToWorld = m4x4.Translation(3, 0, -1) }))
		{
			// A rejected edit must not discard the previous pocket.
			owner.SetWaterExclusions([ExclusionVolume.Sphere((uint)EExclusionMask.Water, new Vector3d(-3, 0, 0), 0.5)]);
			ExpectStatus(EStatus.InvalidArgument, () => owner.SetWaterExclusions([ExclusionVolume.Sphere(0, new Vector3d(0, 0, 0), 1)]));
			engine.WaterExcluded(points, excluded);
			Assert.Equal(new[] { true, false }, excluded);
			engine.Step(1f / 60, substep_count: 4);
			Assert.True(cargo.GetState().m_velocity.m_linear.z < 0);

			// Reverse packed order along the sweep axis. The only shelter is still the offset pocket, not either shape.
			using var distant = engine.CreateBody(sphere, new BodyOptions { MotionType = EMotionType.Static, ObjectToWorld = m4x4.Translation(-20, 0, -1) });
			distant.SetWaterExclusions([ExclusionVolume.Sphere((uint)EExclusionMask.Water, new Vector3d(0, 0, 0), 0.5)]);
			using var tied = engine.CreateBody(sphere, new BodyOptions { MotionType = EMotionType.Static, ObjectToWorld = m4x4.Translation(3, 2, -1) });
			tied.SetWaterExclusions([ExclusionVolume.Sphere((uint)EExclusionMask.Water, new Vector3d(0, 0, 0), 0.5)]);
			var falling = cargo.GetState().m_velocity.m_linear.z;
			engine.Step(1f / 60, 1.0 / 60, substep_count: 4);
			Assert.True(cargo.GetState().m_velocity.m_linear.z < falling);

			// A same-size replacement changes both the CPU query and the next GPU dispatch.
			owner.SetWaterExclusions([ExclusionVolume.Sphere((uint)EExclusionMask.Water, new Vector3d(-2, 0, 0), 0.5)]);
			engine.WaterExcluded(points, excluded);
			Assert.Equal(new[] { false, true }, excluded);
			for (var i = 2; i != 7; ++i)
				engine.Step(1f / 60, i / 60.0, substep_count: 4);

			Assert.True(cargo.GetState().m_velocity.m_linear.z > 0);

			// With no buoyancy targets, the owners remain available to point queries without a water dispatch.
			cargo.Dispose();
			engine.Step(1f / 60, 7.0 / 60, substep_count: 4);
			engine.WaterExcluded(points, excluded);
			Assert.Equal(new[] { false, true }, excluded);
		}

		// The registered owner no longer exists.
		engine.WaterExcluded(points, excluded);
		Assert.Equal(new[] { false, false }, excluded);
		using var exposed = engine.CreateBody(sphere, new BodyOptions { ObjectToWorld = m4x4.Translation(0, 0, -1), MassOrDensity = 250 });
		engine.Step(1f / 60, 8.0 / 60, substep_count: 4);
		Assert.True(exposed.GetState().m_velocity.m_linear.z > 0);
	}

	/// <summary>Moving a leaf shape out of its owner's pocket restores buoyancy on the next frame.</summary>
	[Test]
	public void BodyWaterPocketShapeMove()
	{
		// The owner's own samples start inside its pocket, so the submerged light sphere sinks.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetWater(new WaterConfiguration(0));
		using var sphere = engine.CreateSphere(0.2f);
		using var owner = engine.CreateBody(sphere, new BodyOptions { ObjectToWorld = m4x4.Translation(0, 0, -1), MassOrDensity = 250 });
		owner.SetWaterExclusions([ExclusionVolume.Sphere((uint)EExclusionMask.Water, new Vector3d(0, 0, 0), 0.5)]);
		engine.Step(1f / 60, substep_count: 4);
		Assert.True(owner.GetState().m_velocity.m_linear.z < 0);

		// Outside the pocket the same samples are wet, so buoyancy lifts the sphere. A vertical offset keeps the lift in line with the centre of mass.
		sphere.SetShapeToRoot(m4x4.Translation(0, 0, -1));
		for (var i = 1; i != 6; ++i)
			engine.Step(1f / 60, i / 60.0, substep_count: 4);

		Assert.True(owner.GetState().m_velocity.m_linear.z > 0);
	}

	/// <summary>A wind-sea table marshals as elements, and applies with terrain heights and local winds through the engine.</summary>
	[Test]
	public void Waves()
	{
		// Calm air makes no waves, and wind makes waves.
		var layout = new WaveSpectrumLayout(9.81f, 1024f, 0.5f, 256f, 8, 12);
		const int speed_count = 41;
		var table = new v4[layout.Bands * speed_count];
		WaveSpectrum.SeaTable(layout, 10_000, 0.5f, table);
		Assert.True(table[0].x == 0 && table[(layout.Bands - 1) * speed_count].x == 0);
		Assert.True(Array.Exists(table, row => row.x > 0));

		// Relaxation reaches the targets, and a minimum wavelength removes short components.
		var values = new float[] { 0, 0 };
		WaveSpectrum.Relax(values, new float[] { 1, 2 }, 1e4f, 20f);
		Assert.Equal(2f, values[1]);
		var elements = new WaterFieldElement[layout.ComponentCount];
		var all = WaveSpectrum.Elements(layout, table, 0, elements);
		var long_only = WaveSpectrum.Elements(layout, table, 4, elements);
		Assert.True(all > long_only && long_only > 0);
		Assert.Equal(WaterFieldElement.TypeGerstnerWave, elements[0].m_info.x);
		Assert.True(elements[0].m_wave.y >= 4);
		Assert.True(elements[0].m_info.y > 0);
		ExpectStatus(EStatus.InvalidArgument, () => WaveSpectrum.Elements(layout, table.AsSpan(1), 4, elements));

		// The engine accepts the waves with terrain heights and local winds, keeps its share of a released wind sea, and rejects grids that do
		// not match their arrays.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		var heights = new float[] { -20, -20, 5, 5 };
		var grid = new WindSeaGrid(new v2(-100, -100), 200, 0.5f, 2, 2, layout.Bands, speed_count, layout.Bands);
		var winds = new v2[2 * 2 * layout.Bands];
		winds.AsSpan().Fill(new v2(10, 0));
		engine.SetWaterBathymetry(new Vector2d(-100, -100), 200, 2, 2, heights);
		using (var wind_sea = new WindSea(grid, table, winds))
			engine.SetWaterWindSea(wind_sea);

		engine.SetWater(new WaterConfiguration(0, repeat_period: 1024), elements.AsSpan(0, long_only));

		// The surface heights move with the waves, and the query needs one output per position.
		var points = new[] { new Vector2d(-50, -50), new Vector2d(-50, -50), new Vector2d(30, -70) };
		var surface = new double[points.Length];
		engine.WaterHeights(0, points.AsSpan(0, 2), surface.AsSpan(0, 2));
		engine.WaterHeights(3.7, points.AsSpan(1), surface.AsSpan(1));
		Assert.True(Array.TrueForAll(surface, h => !double.IsNaN(h) && !double.IsInfinity(h)));
		Assert.True(surface[0] != surface[1] && Array.Exists(surface, h => h != 0));
		Assert.Throws<ArgumentException>(() => engine.WaterHeights(0, points, surface.AsSpan(1)));
		Assert.Throws<ArgumentException>(() => engine.SetWaterBathymetry(new Vector2d(0, 0), 1, 3, 3, heights));
		Assert.Throws<ArgumentException>(() => new WindSea(grid, table, winds.AsSpan(1)));
		ExpectStatus(EStatus.InvalidArgument, () => new WindSea(new WindSeaGrid(new v2(-100, -100), 200, 0, 2, 2, layout.Bands, speed_count, layout.Bands), table, winds));
		ExpectStatus(EStatus.InvalidArgument, () => engine.SetWater(new WaterConfiguration(0, breaking_ratio: 0), elements.AsSpan(0, long_only)));
		engine.ClearWaterWindSea();
		engine.ClearWaterBathymetry();
		engine.SetWater(null);
	}

	/// <summary>Terrain supports a falling body, rejects pending mutation and incomplete checkpoints, and can be removed.</summary>
	[Test]
	public void Terrain()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		var band = new TerrainBand(0, 100, 1, 2, 0.5);

		// Disabled bands leave a fixed hill-family datum; cancel its normalized blend for a zero-height plane. A basin threshold above the unit range
		// keeps the flat depression field out of the basin shore band.
		var blend = (0.5 - 0.28) / (0.58 - 0.28);
		var datum = 35 / (2 - blend * blend * (3 - 2 * blend));
		engine.SetTerrain(new TerrainConfiguration(42, 0, 1e6, -datum, 0, 0, 0, 2, band, band, band, band, band, band, band, band));
		engine.SetMaterial(new Material(0, 0.5f, 0, 0, 0, 1));
		using var shape = engine.CreateSphere(0.5f);
		using var body = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(0, 0, 2), Gravity = v4.Zero, MassOrDensity = 1 });
		var commands = new[] { BodyCommand.SetGravity(body.Handle, new v4(0, 0, -9.81f, 0)) };

		// Mutation and serialization cannot invalidate or silently omit the active collision authority.
		engine.BeginStep(1f / 60, commands: commands);
		ExpectStatus(EStatus.StepPending, () => engine.SetTerrain(null));
		engine.CompleteStep();
		ExpectStatus(EStatus.InvalidArgument, () => engine.CheckpointSize());
		for (var step = 0; step != 180; ++step)
			engine.Step(1f / 60, commands: commands);

		// Require support near the sphere radius above the analytically zero-height plane.
		var height = body.GetState().m_object_to_world.pos.z;
		if (height <= 0.45f || height >= 0.55f || float.IsNaN(height))
			throw new Exception($"Terrain sphere did not settle: height={height}, velocity={body.GetState().m_velocity.m_linear}");

		// Removing the source must restore free fall rather than leave cached terrain contacts behind.
		engine.SetTerrain(null);
		for (var step = 0; step != 60; ++step)
			engine.Step(1f / 60, commands: commands);

		// Passing through the former ground rules out retained support after removal.
		Assert.True(body.GetState().m_object_to_world.pos.z < 0);
	}

	/// <summary>Exercise typed identities, bulk stepping, snapshots, checkpoints, and dependency-ordered disposal.</summary>
	[Test]
	public void Lifecycle()
	{
		using var runtime = new Physics();
		var engine = runtime.CreateEngine();
		var shape = engine.CreateSphere(0.5f);
		var body = engine.CreateBody(shape, new BodyOptions
		{
			ObjectToWorld = m4x4.Translation(0.0f, 1.0f, 0.0f),
			MassOrDensity = 1.0f,
			UserTag = 42,
		});

		Span<BodyCommand> commands = stackalloc BodyCommand[1];
		commands[0] = new BodyCommand(
			body.Handle,
			EBodyCommand.ApplyForce,
			m4x4.Identity,
			new SpatialVector(v4.Zero, new v4(0.0f, 1.0f, 0.0f, 0.0f)),
			v4.Zero);
		engine.Step(1.0f / 60.0f, commands: commands);

		Span<BodySnapshot> snapshots = stackalloc BodySnapshot[1];
		Assert.Equal(1, engine.CopySnapshots(snapshots));
		Assert.Equal(body.Handle, snapshots[0].m_body);
		Assert.Equal(shape.Handle, snapshots[0].m_shape);
		Assert.Equal(42UL, snapshots[0].m_user_tag);

		var checkpoint = new byte[engine.CheckpointSize()];
		Assert.Equal(checkpoint.Length, engine.WriteCheckpoint(checkpoint));
		Assert.Equal(1UL, engine.GetDiagnostics().m_completed_step);

		var body_handle = body.Handle;
		body.Dispose();
		shape.Dispose();
		engine.Dispose();

		// Restart into an empty engine and reopen wrappers from immutable snapshot identities.
		using var restored = runtime.CreateEngine();
		restored.ReadCheckpoint(checkpoint);
		Span<BodySnapshot> restored_snapshots = stackalloc BodySnapshot[1];
		Assert.Equal(1, restored.CopySnapshots(restored_snapshots));
		Assert.Equal(body_handle, restored_snapshots[0].m_body);
		using var restored_body = restored.OpenBody(body_handle);
		Assert.Equal(42UL, restored_body.GetState().m_user_tag);
		restored_body.Dispose();
		restored.Dispose();

		checkpoint[checkpoint.Length - 1] ^= 0x5A;
		using var corrupt_target = runtime.CreateEngine();
		ExpectStatus(EStatus.InvalidArgument, () => corrupt_target.ReadCheckpoint(checkpoint));
	}

	/// <summary>Reject owner-thread mutation before a call crosses the managed/native boundary.</summary>
	[Test]
	public void ThreadAffinity()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		Exception? error = null;
		var thread = new Thread(() =>
		{
			try
			{
				engine.Step(1.0f / 60.0f);
			}
			catch (Exception ex)
			{
				error = ex;
			}
		});
		thread.Start();
		thread.Join();
		Assert.Equal(typeof(InvalidOperationException), error?.GetType());
	}

	/// <summary>Prove independent COM leases survive their producing engine and can seed another engine.</summary>
	[Test]
	public void DeviceOwnership()
	{
		using var runtime = new Physics();
		var first = runtime.CreateEngine();
		using var lease = first.AcquireDeviceLease();
		using var clone = lease.Clone();
		first.Dispose();
		Assert.False(lease.IsDisposed);
		Assert.False(clone.IsDisposed);

		using var second = runtime.CreateEngine(device: lease);
		second.Step(1.0f / 60.0f);
	}

	/// <summary>Exercise every public native shape constructor and compound child ownership.</summary>
	[Test]
	public void ShapeSurface()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetMaterial(new Material(1, 0.7f, 0.1f, 0.0f, 0.0f, 500.0f, 0.05f, 0.02f));
		var material = engine.GetMaterial(1);
		Assert.Equal(500.0f, material.m_density);
		Assert.Equal(0.05f, material.m_rolling_resistance);
		Assert.Equal(0.02f, material.m_spin_resistance);
		using var sphere = engine.CreateSphere(0.5f, new ShapeOptions
		{
			ShapeToRoot = m4x4.Translation(-0.75f, 0.0f, 0.0f),
			MaterialId = 1,
		});
		using var box = engine.CreateBox(new v4(1.0f, 0.5f, 0.5f, 0.0f), new ShapeOptions
		{
			ShapeToRoot = m4x4.Translation(+0.75f, 0.0f, 0.0f),
		});
		using var line = engine.CreateLine(1.0f, 0.1f);
		using var triangle = engine.CreateTriangle(
			new v4(-1.0f, -1.0f, 0.0f, 1.0f),
			new v4(+1.0f, -1.0f, 0.0f, 1.0f),
			new v4(0.0f, +1.0f, 0.0f, 1.0f));
		var points = new[]
		{
			new v4(-0.5f, -0.5f, -0.5f, 1.0f),
			new v4(+0.5f, -0.5f, -0.5f, 1.0f),
			new v4(0.0f, +0.5f, -0.5f, 1.0f),
			new v4(0.0f, 0.0f, +0.5f, 1.0f),
		};
		using var polytope = engine.CreatePolytope(points);
		using var cylinder = engine.CreateCylinder(1.0f, 0.25f);
		using var compound = engine.CreateCompound(new[] { sphere, box });
		using var body = engine.CreateBody(compound);

		Assert.Throws<PhysicsException>(() => sphere.Dispose());
		engine.Step(1.0f / 60.0f);
		Assert.Equal(EMotionType.Dynamic, body.GetState().m_motion_type);
	}

	/// <summary>MaterialDensity bodies take each compound leaf's mass from its own material density.</summary>
	[Test]
	public void MaterialDensityCompound()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		engine.SetMaterial(new Material(1, 0.5f, 0.1f, 0.0f, 0.0f, 9000.0f));
		engine.SetMaterial(new Material(2, 0.5f, 0.1f, 0.0f, 0.0f, 1000.0f));

		// Two equal cubes of 0.001 m³ on either side of the origin, one nine times denser than the other.
		using var heavy = engine.CreateBox(new v4(0.1f, 0.1f, 0.1f, 0.0f), new ShapeOptions { ShapeToRoot = m4x4.Translation(+1.0f, 0.0f, 0.0f), MaterialId = 1 });
		using var light = engine.CreateBox(new v4(0.1f, 0.1f, 0.1f, 0.0f), new ShapeOptions { ShapeToRoot = m4x4.Translation(-1.0f, 0.0f, 0.0f), MaterialId = 2 });
		using var compound = engine.CreateCompound(new[] { heavy, light });
		using var body = engine.CreateBody(compound, new BodyOptions { Gravity = v4.Zero, MassMode = EMassMode.MaterialDensity });

		// The masses add, and the centre of mass sits at (9·(+1) + 1·(-1)) / 10 = 0.8.
		var inertia = body.GetState().m_inertia.m_centre_of_mass_and_mass;
		if (Math.Abs(inertia.w - 10.0f) > 1e-3f || Math.Abs(inertia.x - 0.8f) > 1e-4f || Math.Abs(inertia.y) > 1e-5f || Math.Abs(inertia.z) > 1e-5f)
			throw new Exception($"MaterialDensity compound mass properties are wrong: {inertia}");

		// A material without positive density cannot give a leaf mass.
		engine.SetMaterial(new Material(2, 0.5f, 0.1f, 0.0f, 0.0f, 0.0f));
		ExpectStatus(EStatus.InvalidArgument, () => engine.CreateBody(compound, new BodyOptions { MassMode = EMassMode.MaterialDensity }));
	}

	/// <summary>Exercise articulation state, persistent endpoint ownership, internal substeps, diagnostics, and stale generations.</summary>
	[Test]
	public unsafe void ArticulationAndConstraintLifecycle()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		using var root_shape = engine.CreateBox(new v4(0.25f, 0.25f, 0.25f, 0.0f));
		using var child_shape = engine.CreateBox(new v4(0.25f, 0.25f, 0.25f, 0.0f));
		var articulation = CreateTestArticulation(engine, root_shape, child_shape);
		var body = engine.CreateBody(root_shape, new BodyOptions
		{
			ObjectToWorld = m4x4.Translation(0.0f, 0.0f, 1.0f),
			Gravity = v4.Zero,
			MassOrDensity = 1.0f,
		});

		// Whole-tree and flattened joint state round-trip without exposing native storage.
		var state_before = articulation.GetState();
		Assert.Equal(0xA17CUL, state_before.UserTag);
		Assert.Equal(2, state_before.LinkCount);
		Assert.Equal(1, state_before.Positions.Length);
		state_before.Positions[0] = 0.25f;
		state_before.Velocities[0] = -0.5f;
		state_before.Forces[0] = 2.0f;
		state_before.RootForce = new SpatialVector(v4.Zero, new v4(0.0f, 0.0f, -9.8f, 0.0f));
		state_before.Flags |= EArticulationFlags.NeverSleep;
		articulation.SetState(state_before);
		var state_after = articulation.GetState();
		Assert.Equal(0.25f, state_after.Positions[0]);
		Assert.Equal(-0.5f, state_after.Velocities[0]);
		Assert.Equal(2.0f, state_after.Forces[0]);
		Assert.True((state_after.Flags & EArticulationFlags.NeverSleep) != 0);

		// Persistent link fields remain independent from the generalized coordinate streams.
		var link_force = new SpatialVector(new v4(0.0f, 1.0f, 0.0f, 0.0f), new v4(1.0f, 0.0f, 0.0f, 0.0f));
		articulation.SetLinkForce(1, link_force);
		articulation.ApplyLinkForce(1, link_force);
		articulation.SetLinkGravity(1, new v4(0.0f, 0.0f, -9.8f, 0.0f));
		var links = articulation.CopyLinks();
		Assert.Equal(2, links.Length);
		Assert.Equal(-1, links[0].m_parent_index);
		Assert.Equal(0, links[1].m_parent_index);
		Assert.Equal(2.0f, links[1].m_external_force.m_linear.x);
		Assert.Equal(-9.8f, links[1].m_gravity.z);

		// A persistent coupled endpoint retains both dynamics owners until its declaration is destroyed.
		var options = D6ConstraintOptions.Weld(
			ConstraintFrame.ForBody(body, m4x4.Identity),
			ConstraintFrame.ForLink(articulation, 1, m4x4.Identity));
		var constraint = engine.CreateConstraint(options);
		var constraint_state = constraint.GetState();
		Assert.False(constraint_state.Broken);
		Assert.Equal(EConstraintEndpoint.RigidBody, constraint_state.Options.FrameA.Type);
		Assert.Equal(EConstraintEndpoint.ArticulationLink, constraint_state.Options.FrameB.Type);
		ExpectStatus(EStatus.InvalidArgument, () => body.Dispose());
		ExpectStatus(EStatus.InvalidArgument, () => articulation.Dispose());

		// Mutable declarations preserve stable identity and participate in one frame-wide GPU transaction.
		constraint_state.Options.Angular[0] = ConstraintAxis.Driven(0.0f, 0.25f, 0.0f, 1.0f, 1000.0f);
		constraint.Update(constraint_state.Options);

		// A batch applies its updates in one native call and is left empty for reuse
		var batch = new ConstraintUpdateBatch(engine);
		constraint_state.Options.Angular[0] = ConstraintAxis.Driven(0.0f, 0.5f, 0.0f, 1.0f, 1000.0f);
		batch.Add(constraint, constraint_state.Options);
		Assert.Equal(1, batch.Count);
		engine.UpdateConstraints(batch);
		Assert.Equal(0, batch.Count);
		Assert.Equal(0.5f, constraint.GetState().Options.Angular[0].m_target_velocity);
		constraint.SetEnabled(false);
		constraint.SetEnabled(true);
		constraint.Repair();
		engine.Step(1.0f / 120.0f, substep_count: 2);
		var diagnostics = engine.GetDiagnostics();
		Assert.Equal(1, diagnostics.m_articulation_count);
		Assert.Equal(1, diagnostics.m_constraint_count);
		Assert.Equal(1, diagnostics.m_coupled.m_constraint_count);
		Assert.Equal(1, diagnostics.m_frame_output.m_readback_count);
		Assert.Equal(EStepFailure.None, diagnostics.m_failure.m_reason);
		ExpectStatus(EStatus.InvalidArgument, () => engine.CheckpointSize());

		// Destroyed generations reject direct ABI access after managed wrappers have relinquished ownership.
		var constraint_handle = constraint.Handle;
		constraint.Dispose();
		ExpectStatus(EStatus.StaleHandle, () => Native.Check(Native.Physics_ConstraintRepair(engine.Handle, constraint_handle.Value)));
		var articulation_handle = articulation.Handle;
		articulation.Dispose();
		uint link_count;
		ExpectStatus(EStatus.StaleHandle, () => Native.Check(Native.Physics_ArticulationLinksCopy(engine.Handle, articulation_handle.Value, null, 0, out link_count)));
		body.Dispose();
	}

	/// <summary>Repeated D6 replacements retain the final owners and reject changed invalid frames atomically.</summary>
	[Test]
	public void ConstraintBatchFrameReuse()
	{
		// Start with two interchangeable owners so the matrix alone cannot identify the endpoint.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		using var shape = engine.CreateBox(new v4(1, 1, 1, 0));
		using var first = engine.CreateBody(shape, new BodyOptions { MassOrDensity = 1 });
		using var second = engine.CreateBody(shape, new BodyOptions { MassOrDensity = 1 });
		var original = ConstraintFrame.ForBody(first, m4x4.Identity);
		var options = D6ConstraintOptions.Weld(ConstraintFrame.World(m4x4.Identity), original);
		using var constraint = engine.CreateConstraint(options);
		var batch = new ConstraintUpdateBatch(engine);

		// Returning to the committed endpoint must undo the intermediate transfer, without losing changes to other fields.
		options.FrameB = ConstraintFrame.ForBody(second, m4x4.Identity);
		batch.Add(constraint, options);
		options.FrameB = original;
		options.FrameA = ConstraintFrame.World(m4x4.Translation(1, 2, 3));
		options.Angular[2] = ConstraintAxis.Driven(1, 2, 3, 4, 5);
		batch.Add(constraint, options);
		engine.UpdateConstraints(batch);
		second.Dispose();
		ExpectStatus(EStatus.InvalidArgument, () => first.Dispose());
		var accepted = constraint.GetState().Options;
		Assert.Equal(1f, accepted.FrameA.ConstraintToBody.pos.x);
		Assert.Equal(options.Angular[2], accepted.Angular[2]);

		// A different matrix on the same body still requires validation. Even the valid first entry must not take effect.
		options.Angular[2] = ConstraintAxis.Free;
		batch.Add(constraint, options);
		options.FrameB = ConstraintFrame.ForBody(first, m4x4.Translation(float.NaN, 0, 0));
		batch.Add(constraint, options);
		ExpectStatus(EStatus.InternalError, () => engine.UpdateConstraints(batch));
		Assert.Equal(0, batch.Count);
		Assert.Equal(accepted.Angular[2], constraint.GetState().Options.Angular[2]);
	}

	/// <summary>Marshal break events and nested diagnostics while retaining the one-readback frame contract.</summary>
	[Test]
	public void ConstraintBreakEventsAndDiagnostics()
	{
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		using var shape = engine.CreateBox(new v4(1.0f, 1.0f, 1.0f, 0.0f));
		using var body = engine.CreateBody(shape, new BodyOptions
		{
			Gravity = v4.Zero,
			MassOrDensity = 1.0f,
			Momentum = new SpatialVector(v4.Zero, new v4(10.0f, 0.0f, 0.0f, 0.0f)),
		});
		var options = D6ConstraintOptions.Weld(
			ConstraintFrame.World(m4x4.Identity),
			ConstraintFrame.ForBody(body, m4x4.Identity));
		options.BreakForce = 0.01f;
		using var constraint = engine.CreateConstraint(options);

		// A bounded break is edge-triggered and returned through the frame's existing packed readback.
		engine.Step(1.0f / 60.0f, substep_count: 2);
		var events = new PhysicsEvent[engine.EventCount()];
		Assert.Equal(events.Length, engine.CopyEvents(events));
		var break_event_index = -1;
		for (var i = 0; i != events.Length; ++i)
		{
			if (events[i].m_type == EPhysicsEvent.ConstraintBreak && events[i].m_constraint == constraint.Handle)
				break_event_index = i;
		}
		Assert.True(break_event_index >= 0);
		var break_event = events[break_event_index];
		Assert.True(break_event.m_break_force >= options.BreakForce);
		Assert.True(break_event.m_substep_index >= 0 && break_event.m_substep_index < 2);
		Assert.True(constraint.GetState().Broken);

		// Diagnostics expose stable feature counts and exactly one readback for all internal substeps.
		var diagnostics = engine.GetDiagnostics();
		Assert.Equal(1UL, diagnostics.m_submitted_step);
		Assert.Equal(1UL, diagnostics.m_completed_step);
		Assert.Equal(1, diagnostics.m_constraint_count);
		Assert.Equal(1, diagnostics.m_constraints.m_breakable_count);
		Assert.Equal(1, diagnostics.m_frame_output.m_readback_count);
		Assert.Equal(EStepFailure.None, diagnostics.m_failure.m_reason);
		constraint.Repair();
		Assert.False(constraint.GetState().Broken);
	}

	/// <summary>Invalidate managed dependants after native engine teardown in dependency order.</summary>
	[Test]
	public void EngineOwnsConstraintDependencies()
	{
		using var runtime = new Physics();
		var engine = runtime.CreateEngine();
		var root_shape = engine.CreateBox(new v4(0.25f, 0.25f, 0.25f, 0.0f));
		var child_shape = engine.CreateBox(new v4(0.25f, 0.25f, 0.25f, 0.0f));
		var articulation = CreateTestArticulation(engine, root_shape, child_shape);
		var body = engine.CreateBody(root_shape);
		var constraint = engine.CreateConstraint(new D6ConstraintOptions(
			ConstraintFrame.ForBody(body, m4x4.Identity),
			ConstraintFrame.ForLink(articulation, 1, m4x4.Identity)));

		// Native engine destruction owns the dependency graph; every managed identity becomes unusable afterward.
		engine.Dispose();
		Assert.True(constraint.IsDisposed);
		Assert.True(articulation.IsDisposed);
		Assert.True(body.IsDisposed);
		Assert.True(root_shape.IsDisposed);
		Assert.True(child_shape.IsDisposed);
	}

	/// <summary>Adjacent loads must have the same torque, wake effects and failure boundaries as individual commands.</summary>
	[Test]
	public void OrderedForceRuns()
	{
		// An off-centre shape makes the world-space lever arm depend on the current rotation.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		using var shape = engine.CreateSphere(0.5f);
		shape.SetShapeToRoot(m4x4.Translation(0, 0, -1));
		using var body = engine.CreateBody(shape);
		using var other = engine.CreateBody(shape);
		var handle = body.Handle;
		var load = new SpatialVector(new v4(1, 2, 3, 0), new v4(4, -5, 6, 0));
		var at = new v4(0.25f, -1, 2, 0);
		var first = BodyCommand.ApplyForce(handle, load, at);
		var reverse = BodyCommand.ApplyForce(handle, new SpatialVector(-load.m_angular, -load.m_linear), at);

		// A bad later record must not apply the valid prefix, even inside a run.
		engine.ApplyCommands([BodyCommand.Sleep(handle)]);
		var invalid = new BodyCommand(handle, EBodyCommand.ApplyForce, m4x4.Identity, load, v4.Origin);
		ExpectStatus(EStatus.InvalidArgument, () => engine.ApplyCommands([first, invalid]));
		ExpectStatus(EStatus.InvalidArgument, () => engine.ApplyCommands([first, BodyCommand.SetMotionType(handle, EMotionType.Kinematic, SpatialVector.Zero), first]));
		Assert.True((body.GetState().m_flags & EBodyFlags.Sleeping) != 0);

		// The first load wakes the sleeper even though the second cancels it.
		engine.ApplyCommands([first, reverse]);
		Assert.True((body.GetState().m_flags & EBodyFlags.Sleeping) == 0);
		Assert.True(body.GetState().m_force.Equals(SpatialVector.Zero));

		// Compare a mixed batch with exactly the same commands applied one at a time.
		BodyCommand[] commands = [
			first, BodyCommand.ApplyForce(handle, load, v4.Zero),
			BodyCommand.SetTransform(handle, m4x4.TransformDeg(20, 30, 40, v4.Origin)),
			first, first, BodyCommand.ApplyForce(other.Handle, load, at), reverse,
		];
		var initial = body.GetState();
		var initial_other = other.GetState();
		engine.ApplyCommands(commands);
		var actual = body.GetState().m_force;
		var actual_other = other.GetState().m_force;
		body.SetState(initial);
		other.SetState(initial_other);
		foreach (var command in commands)
		{
			// A single command cannot share a pose or handle with its neighbour.
			engine.ApplyCommands([command]);
		}
		Assert.True(body.GetState().m_force.Equals(actual));
		Assert.True(other.GetState().m_force.Equals(actual_other));

		// The last switch for each body governs the following run, independently of other entries in the batch.
		engine.ApplyCommands([
			BodyCommand.SetMotionType(handle, EMotionType.Kinematic, SpatialVector.Zero),
			BodyCommand.SetMotionType(other.Handle, EMotionType.Kinematic, SpatialVector.Zero),
			BodyCommand.SetMotionType(handle, EMotionType.Dynamic, SpatialVector.Zero),
			first, reverse,
		]);
		Assert.Equal(EMotionType.Dynamic, body.GetState().m_motion_type);
		Assert.Equal(EMotionType.Kinematic, other.GetState().m_motion_type);
	}

	/// <summary>Filtered snapshots must match the enabled subset of a complete copy across changes in slot ownership and motion.</summary>
	[Test]
	public void FilteredSnapshots()
	{
		// Interleave a static body with two movers so neither a prefix nor a suffix is correct.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		using var shape = engine.CreateBox(new v4(1, 1, 1, 0));
		using var first = engine.CreateBody(shape);
		using var scenery = engine.CreateBody(shape, new BodyOptions { MotionType = EMotionType.Static, ObjectToWorld = m4x4.Translation(4, 0, 0) });
		using var held = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(8, 0, 0) });
		engine.ApplyCommands(new[] { BodyCommand.SetMotionType(held.Handle, EMotionType.Kinematic, SpatialVector.Zero) });
		var all = new BodySnapshot[3];
		var moving = new BodySnapshot[2];
		const EMotionMask mask = EMotionMask.Dynamic | EMotionMask.Kinematic;

		// Compare complete records, including transforms, momentum, sleeping flags and handle generations.
		void Compare()
		{
			// Traverse the complete copy in native order, ignoring stale storage past the valid prefix.
			var count = engine.CopySnapshots(all);
			var copied = engine.CopySnapshots(mask, moving, out var enabled);
			Assert.Equal(count, enabled);
			var expected = all.Take(count).Where(x => x.m_motion_type != EMotionType.Static).ToArray();
			Assert.Equal(expected.Length, copied);
			for (var i = 0; i != copied; ++i)
			{
				// Compare fields rather than padding.
				Assert.True(expected[i].Equals(moving[i]));
			}
		}
		Compare();
		Assert.Equal(0, engine.CopySnapshots(EMotionMask.None, Span<BodySnapshot>.Empty, out var total));
		Assert.Equal(3, total);
		ExpectStatus(EStatus.BufferTooSmall, () => engine.CopySnapshots(mask, moving.AsSpan(0, 1), out _));

		// Disabled slots are absent from both counts. Reusing a destroyed slot must return the new generation.
		engine.ApplyCommands(new[] { BodyCommand.SetEnabled(first.Handle, false) });
		Compare();
		engine.ApplyCommands(new[] { BodyCommand.SetEnabled(first.Handle, true), BodyCommand.Wake(first.Handle) });
		Compare();
		first.Dispose();
		using var replacement = engine.CreateBody(shape);
		Compare();
		Assert.True(moving.Any(x => x.m_body.Equals(replacement.Handle)));
	}

	/// <summary>Reject stale/cross-engine handles, invalid lifetime order, insufficient buffers, and split-step misuse.</summary>
	[Test]
	public void ValidationAndMisuse()
	{
		using var runtime = new Physics();
		using var first = runtime.CreateEngine();
		using var second = runtime.CreateEngine();
		using var shape = first.CreateBox(new v4(1.0f, 1.0f, 1.0f, 0.0f));
		var body = first.CreateBody(shape);
		Assert.Throws<PhysicsException>(() => shape.Dispose());

		var cross_engine = new[] { BodyCommand.Wake(body.Handle) };
		ExpectStatus(EStatus.InvalidHandle, () => second.ApplyCommands(cross_engine));

		first.BeginStep(1.0f / 60.0f);
		ExpectStatus(EStatus.StepPending, () => first.BeginStep(1.0f / 60.0f));
		first.CompleteStep();
		ExpectStatus(EStatus.NoStepPending, () => first.CompleteStep());

		var too_small = Array.Empty<BodySnapshot>();
		ExpectStatus(EStatus.BufferTooSmall, () => first.CopySnapshots(too_small));

		var invalid_force = new[]
		{
			new BodyCommand(body.Handle, EBodyCommand.ApplyForce, m4x4.Identity, SpatialVector.Zero, v4.Origin),
		};
		ExpectStatus(EStatus.InvalidArgument, () => first.ApplyCommands(invalid_force));

		var stale_handle = body.Handle;
		body.Dispose();
		var stale = new[] { BodyCommand.Wake(stale_handle) };
		ExpectStatus(EStatus.StaleHandle, () => first.ApplyCommands(stale));

		// Application points are world-oriented offsets from the model origin, not absolute homogeneous positions.
		Assert.Throws<ArgumentException>(() => BodyCommand.ApplyForce(stale_handle, SpatialVector.Zero, v4.Origin));
	}

	/// <summary>Create the canonical two-link floating articulation used by managed ABI lifecycle tests.</summary>
	/// <summary>Round-trip the collision filter, ignore pairs, motion-type commands, and contact impulses through the managed API and a checkpoint.</summary>
	[Test]
	public void KinematicAndFilterRoundTrip()
	{
		// The world filter is engine configuration and reads back unchanged.
		using var runtime = new Physics();
		var engine = runtime.CreateEngine(new EngineOptions { WorldCollisionLayer = 2U, WorldCollisionMask = 6U });
		Assert.Equal(2U, engine.GetOptions().WorldCollisionLayer);
		Assert.Equal(6U, engine.GetOptions().WorldCollisionMask);

		// Two overlapping boxes and a far box that will change motion type. No gravity, so only commands and contacts move them.
		var shape = engine.CreateBox(new v4(1.0f, 1.0f, 1.0f, 0.0f));
		var a = engine.CreateBody(shape, new BodyOptions { Gravity = v4.Zero, MassOrDensity = 1.0f, CollisionLayer = 4U, CollisionMask = 5U });
		var b = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(0.5f, 0.0f, 0.0f), Gravity = v4.Zero, MassOrDensity = 1.0f });
		var k = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(10.0f, 0.0f, 0.0f), Gravity = v4.Zero, MassOrDensity = 1.0f });

		// The body filter is part of the body state.
		var state = a.GetState();
		Assert.Equal(4U, state.m_collision_layer);
		Assert.Equal(5U, state.m_collision_mask);
		a.SetState(new RigidBodyState(state.m_object_to_world, state.m_inertia, state.m_momentum, state.m_velocity, state.m_force, state.m_gravity, state.m_user_tag, state.m_motion_type, state.m_flags, 4U, 7U));
		Assert.Equal(7U, a.GetState().m_collision_mask);
		Assert.Equal(1U, b.GetState().m_collision_layer);

		// An ignore pair removes the contact between the overlapping boxes, so they do not separate.
		a.SetCollisionIgnored(b, true);
		var pairs = engine.GetCollisionIgnoredPairs();
		Assert.Equal(1, pairs.Length);
		Assert.True((pairs[0].A == a.Handle && pairs[0].B == b.Handle) || (pairs[0].A == b.Handle && pairs[0].B == a.Handle));
		Span<BodyCommand> commands = stackalloc BodyCommand[1];
		commands[0] = BodyCommand.SetMotionType(k.Handle, EMotionType.Kinematic, new SpatialVector(v4.Zero, new v4(1.0f, 0.0f, 0.0f, 0.0f)));
		engine.Step(1.0f / 60.0f, commands: commands);
		Assert.Equal(0, CountContacts(engine, a.Handle, b.Handle));
		Assert.True(Math.Abs(a.GetState().m_object_to_world.pos.x) < 1e-6f);

		// The switch to Kinematic keeps the twist. A target sets the twist that reaches it in one step.
		var dt = 1.0f / 60.0f;
		var k_state = k.GetState();
		Assert.Equal(EMotionType.Kinematic, k_state.m_motion_type);
		Assert.Equal(1.0, k_state.m_velocity.m_linear.x, 1e-5);
		var target_x = k_state.m_object_to_world.pos.x + 0.1f;
		commands[0] = BodyCommand.SetKinematicTarget(k.Handle, m4x4.Translation(target_x, 0.0f, 0.0f));
		engine.Step(dt, commands: commands);
		Assert.Equal(target_x, k.GetState().m_object_to_world.pos.x, 1e-4);
		Assert.Equal(0.1 / dt, k.GetState().m_velocity.m_linear.x, 1e-2);

		// Removing the ignore pair restores contact. Closing motion requires an impulse; overlap alone can use split-position correction.
		a.SetCollisionIgnored(b, false);
		Assert.Equal(0, engine.GetCollisionIgnoredPairs().Length);
		commands[0] = BodyCommand.SetVelocity(a.Handle, new SpatialVector(v4.Zero, new v4(1.0f, 0.0f, 0.0f, 0.0f)));
		engine.Step(dt, commands: commands);
		Assert.True(CountContacts(engine, a.Handle, b.Handle) > 0);
		Assert.True(MaxNormalImpulse(engine, a.Handle, b.Handle) > 0.0f);

		// The ignore pair and the filter survive a checkpoint into a new engine.
		a.SetCollisionIgnored(b, true);
		var checkpoint = new byte[engine.CheckpointSize()];
		engine.WriteCheckpoint(checkpoint);
		var (a_handle, k_handle) = (a.Handle, k.Handle);
		engine.Dispose();
		using var restored = runtime.CreateEngine();
		restored.ReadCheckpoint(checkpoint);
		Assert.Equal(1, restored.GetCollisionIgnoredPairs().Length);
		Assert.Equal(7U, restored.OpenBody(a_handle).GetState().m_collision_mask);
		Assert.Equal(2U, restored.GetOptions().WorldCollisionLayer);

		// Static stops the body; Dynamic releases it with the given velocity.
		var restored_k = restored.OpenBody(k_handle);
		commands[0] = BodyCommand.SetMotionType(k_handle, EMotionType.Static, SpatialVector.Zero);
		restored.Step(dt, commands: commands);
		Assert.Equal(EMotionType.Static, restored_k.GetState().m_motion_type);
		Assert.Equal(0.0, restored_k.GetState().m_velocity.m_linear.x, 1e-6);
		commands[0] = BodyCommand.SetMotionType(k_handle, EMotionType.Dynamic, new SpatialVector(v4.Zero, new v4(0.0f, 0.0f, 2.0f, 0.0f)));
		restored.Step(dt, commands: commands);
		Assert.Equal(EMotionType.Dynamic, restored_k.GetState().m_motion_type);
		Assert.Equal(2.0, FindSnapshot(restored, k_handle).m_velocity.m_linear.z, 1e-4);
	}

	/// <summary>
	/// A kinematic carrier holds an overlapping kinematic toy (an ignore pair stops them pushing each other apart). The toy pushes a third body
	/// along the path, then is released as a dynamic body with a chosen velocity.
	/// </summary>
	[Test]
	public void KinematicCarryAndRelease()
	{
		// Bodies start dynamic and switch to kinematic by command. The pusher overlaps the carrier by 0.1 m.
		using var runtime = new Physics();
		using var engine = runtime.CreateEngine();
		var shape = engine.CreateBox(new v4(1.0f, 1.0f, 1.0f, 0.0f));
		var carrier = engine.CreateBody(shape, new BodyOptions { Gravity = v4.Zero });
		var toy = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(0.9f, 0.0f, 0.0f), Gravity = v4.Zero });
		var other = engine.CreateBody(shape, new BodyOptions { ObjectToWorld = m4x4.Translation(2.5f, 0.0f, 0.0f), Gravity = v4.Zero });
		carrier.SetCollisionIgnored(toy, true);

		// Move the carrier and toy together at 3 m/s for half a second. The toy reaches the third body after about 0.2 s.
		var dt = 1.0f / 60.0f;
		var twist = new SpatialVector(v4.Zero, new v4(3.0f, 0.0f, 0.0f, 0.0f));
		Span<BodyCommand> commands = stackalloc BodyCommand[2];
		commands[0] = BodyCommand.SetMotionType(carrier.Handle, EMotionType.Kinematic, twist);
		commands[1] = BodyCommand.SetMotionType(toy.Handle, EMotionType.Kinematic, twist);
		engine.Step(dt, commands: commands);
		for (var i = 0; i != 30; ++i)
		{
			// The carrier and toy never collide, and the kinematic pair keeps its exact spacing.
			engine.Step(dt);
			Assert.Equal(0, CountContacts(engine, carrier.Handle, toy.Handle));
			Assert.Equal(0.9, toy.GetState().m_object_to_world.pos.x - carrier.GetState().m_object_to_world.pos.x, 1e-4);
		}

		// The toy has pushed the third body forward at no less than the toy's speed.
		var pushed = FindSnapshot(engine, other.Handle);
		Assert.True(pushed.m_object_to_world.pos.x > 2.6f);
		Assert.True(pushed.m_velocity.m_linear.x > 2.9f);

		// Release the toy upwards. It keeps its stored mass, and with no contacts it moves at exactly the release velocity.
		Span<BodyCommand> release = stackalloc BodyCommand[1];
		release[0] = BodyCommand.SetMotionType(toy.Handle, EMotionType.Dynamic, new SpatialVector(v4.Zero, new v4(0.0f, 0.0f, 4.0f, 0.0f)));
		engine.Step(dt, commands: release);
		var released = FindSnapshot(engine, toy.Handle);
		Assert.Equal(EMotionType.Dynamic, released.m_motion_type);
		Assert.Equal(4.0, released.m_velocity.m_linear.z, 1e-3);
		Assert.Equal(0.0, released.m_velocity.m_linear.x, 1e-3);
	}

	/// <summary>Count the contact events between two bodies from the last step.</summary>
	private static int CountContacts(Engine engine, BodyHandle a, BodyHandle b)
	{
		// Contacts are unordered pairs, so match either order.
		var events = new PhysicsEvent[engine.EventCount()];
		engine.CopyEvents(events);
		return events.Count(e => e.m_type == EPhysicsEvent.Contact && ((e.m_body_a == a && e.m_body_b == b) || (e.m_body_a == b && e.m_body_b == a)));
	}

	/// <summary>The largest normal impulse of the contact events between two bodies from the last step.</summary>
	private static float MaxNormalImpulse(Engine engine, BodyHandle a, BodyHandle b)
	{
		// Contacts are unordered pairs, so match either order.
		var events = new PhysicsEvent[engine.EventCount()];
		engine.CopyEvents(events);
		return events
			.Where(e => e.m_type == EPhysicsEvent.Contact && ((e.m_body_a == a && e.m_body_b == b) || (e.m_body_a == b && e.m_body_b == a)))
			.Select(e => e.m_normal_impulse)
			.DefaultIfEmpty(0.0f)
			.Max();
	}

	/// <summary>Find one body's snapshot from the last completed step.</summary>
	private static BodySnapshot FindSnapshot(Engine engine, BodyHandle body)
	{
		// Snapshots are not ordered by handle, so search all of them.
		var snapshots = new BodySnapshot[engine.SnapshotCount()];
		engine.CopySnapshots(snapshots);
		return snapshots.First(s => s.m_body == body);
	}

	private static Articulation CreateTestArticulation(Engine engine, Shape root_shape, Shape child_shape)
	{
		var inertia = new BodyInertia(
			new v4(1.0f, 1.0f, 1.0f, 0.0f),
			v4.Zero,
			v4.Zero,
			1.0f);
		var links = new[]
		{
			new ArticulationLinkOptions(root_shape, -1)
			{
				Inertia = inertia,
				Flags = EArticulationLinkFlags.CollideSelf,
			},
			new ArticulationLinkOptions(child_shape, 0)
			{
				Inertia = inertia,
				Flags = EArticulationLinkFlags.CollideSelf,
			},
		};
		var joints = new[]
		{
			new ArticulationJointOptions(
				m4x4.Translation(0.0f, 0.0f, 1.0f),
				m4x4.Identity,
				new ArticulationAxis(new v4(0.0f, 0.0f, 1.0f, 0.0f), EArticulationAxis.Revolute)),
		};
		return engine.CreateArticulation(
			new ArticulationOptions
			{
				RootToWorld = m4x4.Translation(0.0f, 0.0f, 2.0f),
				UserTag = 0xA17CUL,
				RootType = EArticulationRoot.Floating,
			},
			links,
			joints);
	}

	/// <summary>Compare one managed blittable record against native ABI discovery.</summary>
	private static void AssertNativeSize(int struct_id, int managed_size)
	{
		Native.Check(Native.Physics_StructSize(struct_id, out var native_size));
		Assert.Equal((uint)managed_size, native_size);
	}

	/// <summary>Require one native call to fail with a specific stable ABI status.</summary>
	private static void ExpectStatus(EStatus expected, Action action)
	{
		try
		{
			action();
			throw new Rylogic.UnitTests.UnitTestException($"Expected native status {expected}.");
		}
		catch (PhysicsException ex)
		{
			Assert.Equal(expected, ex.Status);
		}
	}
}
#endif
