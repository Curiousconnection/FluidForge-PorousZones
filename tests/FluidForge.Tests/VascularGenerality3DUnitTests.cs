using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Xunit;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Tests
{
    /// <summary>
    /// Regression tests for the kernel fixes found by the 3D generality stress test (plan 9.9). Runs in the sequential
    /// collection: its multi-threaded engine builds must not overlap the timing-sensitive runtime test of VascularKernelTests.
    /// </summary>
    [Collection(ProcessWideStateCollection.Name)]
    public sealed class VascularGenerality3DUnitTests
    {
        // ---------------------------------------------------------------- SDF primitives (9.9 a)

        [Fact]
        public void AnnularRing_With_Zero_Inner_Radius_Is_A_Solid_Cylinder()
        {
            // Bug: inner radius 0 made the axis a wall (distance r to the axis), KeepIn -8.85 mm at an inlet on the axis.
            var cyl = new KV.AnnularRingKeepIn(0f, 40f, -75f, 75f, Vector3.Zero, Vector3.UnitX);
            Assert.Equal(40f, cyl.EvaluateDistanceAndGradient(Vector3.Zero, out _), 3);
            Assert.Equal(40f, cyl.EvaluateDistanceAndGradient(new Vector3(10f, 0f, 0f), out _), 3);
            float d = cyl.EvaluateDistanceAndGradient(new Vector3(0f, 30f, 0f), out Vector3 g);
            Assert.Equal(10f, d, 3);
            Assert.True(Vector3.Distance(g, -Vector3.UnitY) < 1e-4f);
            Assert.Equal(5f, cyl.EvaluateDistanceAndGradient(new Vector3(70f, 0f, 0f), out _), 3);
            // The hollow (stator) case is unchanged
            var ring = new KV.AnnularRingKeepIn(46f, 94f, 6f, 54f);
            Assert.InRange(ring.EvaluateDistanceAndGradient(new Vector3(50f, 0f, 25f), out _), 3.99f, 4.01f);
        }

        [Fact]
        public void New_Sdf_Primitives_Are_Exact_Unit_Gradient_Distance_Fields()
        {
            var frame = new KV.VascularFrame3(new Vector3(1f, 1f, 0f), new Vector3(-1f, 1f, 0.3f));
            Vector3 c = new(5f, -3f, 2f);
            var box = new KV.OrientedBoxKeepIn(c, new Vector3(10f, 5f, 3f), frame);
            Assert.Equal(3f, box.EvaluateDistanceAndGradient(c, out Vector3 g0), 4);
            Assert.True(MathF.Abs(MathF.Abs(Vector3.Dot(g0, frame.W)) - 1f) < 1e-4f);
            Assert.Equal(-10f, box.EvaluateDistanceAndGradient(c + 13f * frame.W, out Vector3 gOut), 3);
            Assert.True(Vector3.Distance(gOut, -frame.W) < 1e-4f);
            Assert.Equal(-5f, box.EvaluateDistanceAndGradient(c + frame.ToWorld(new Vector3(13f, 9f, 0f)), out _), 3);

            var obs = new KV.OrientedBoxObstacleSdf(c, new Vector3(10f, 5f, 3f), frame);
            var sphere = new KV.SphereKeepIn(Vector3.Zero, 50f, 20f);
            Assert.Equal(10f, sphere.EvaluateDistanceAndGradient(new Vector3(30f, 0f, 0f), out Vector3 gs), 3);
            Assert.True(Vector3.Distance(gs, Vector3.UnitX) < 1e-4f);
            Assert.Equal(5f, sphere.EvaluateDistanceAndGradient(new Vector3(0f, 0f, 45f), out gs), 3);
            Assert.True(Vector3.Distance(gs, -Vector3.UnitZ) < 1e-4f);

            // Unit gradient = finite-difference gradient (Eikonal property) away from medial axes
            var rng = new Random(3);
            foreach (Func<Vector3, (float, Vector3)> f in new Func<Vector3, (float, Vector3)>[]
            {
                p => (box.EvaluateDistanceAndGradient(p, out var gg), gg),
                p => (obs.EvaluateDistanceAndGradient(p, out var gg), gg),
                p => (sphere.EvaluateDistanceAndGradient(p, out var gg), gg)
            })
            {
                int checkedPts = 0;
                for (int i = 0; i < 400 && checkedPts < 60; i++)
                {
                    var p = new Vector3((float)(rng.NextDouble() * 80 - 40), (float)(rng.NextDouble() * 80 - 40), (float)(rng.NextDouble() * 80 - 40));
                    var (_, ga) = f(p);
                    const float h = 1e-2f;
                    var fd = new Vector3(f(p + h * Vector3.UnitX).Item1 - f(p - h * Vector3.UnitX).Item1,
                                         f(p + h * Vector3.UnitY).Item1 - f(p - h * Vector3.UnitY).Item1,
                                         f(p + h * Vector3.UnitZ).Item1 - f(p - h * Vector3.UnitZ).Item1) / (2f * h);
                    if (MathF.Abs(fd.Length() - 1f) > 0.02f) continue;   // medial axis / kink: FD undefined
                    Assert.True(MathF.Abs(ga.Length() - 1f) < 1e-3f);
                    Assert.True(Vector3.Distance(ga, fd) < 0.02f, $"gradient {ga} vs FD {fd} at {p}");
                    checkedPts++;
                }
                Assert.True(checkedPts >= 40);
            }
        }

        [Fact]
        public void Union_KeepIn_Is_Exact_Outside_And_A_Conservative_Lower_Bound_Inside()
        {
            var a = new KV.OrientedBoxKeepIn(new Vector3(85f, 30f, 20f), new Vector3(85f, 30f, 20f), KV.VascularFrame3.Identity);
            var b = new KV.OrientedBoxKeepIn(new Vector3(30f, 85f, 20f), new Vector3(30f, 85f, 20f), KV.VascularFrame3.Identity);
            var l = new KV.UnionKeepInSdf(new KV.ISdfKeepIn[] { a, b });
            // outside, next to the re-entrant corner: exact distance to the nearer arm
            Assert.Equal(-10f, l.EvaluateDistanceAndGradient(new Vector3(100f, 70f, 20f), out _), 3);
            // inside the overlap, diagonal to the concave edge (60,60): true clearance = 5*sqrt(2), bound = 5
            float d = l.EvaluateDistanceAndGradient(new Vector3(55f, 55f, 20f), out _);
            Assert.InRange(d, 4.99f, 5.0f * MathF.Sqrt(2f));
            // far from the seam: exact
            Assert.Equal(20f, l.EvaluateDistanceAndGradient(new Vector3(150f, 30f, 20f), out _), 3);

            // The same L as an exact extruded polygon: true clearance at the re-entrant edge, exact outside, unit gradient
            var poly = new[] { new Vector2(0f, 0f), new Vector2(170f, 0f), new Vector2(170f, 60f), new Vector2(60f, 60f), new Vector2(60f, 170f), new Vector2(0f, 170f) };
            var prism = new KV.ExtrudedPolygonKeepIn(Vector3.Zero, KV.VascularFrame3.Identity, poly, 0f, 40f);
            Assert.Equal(5f * MathF.Sqrt(2f), prism.EvaluateDistanceAndGradient(new Vector3(55f, 55f, 20f), out Vector3 gp), 3);
            Assert.True(Vector3.Distance(gp, Vector3.Normalize(new Vector3(-1f, -1f, 0f))) < 1e-4f);
            Assert.Equal(-10f, prism.EvaluateDistanceAndGradient(new Vector3(100f, 70f, 20f), out _), 3);
            Assert.Equal(20f, prism.EvaluateDistanceAndGradient(new Vector3(150f, 30f, 20f), out _), 3);
            Assert.Equal(-5f, prism.EvaluateDistanceAndGradient(new Vector3(100f, 30f, 45f), out Vector3 gz), 3);
            Assert.True(Vector3.Distance(gz, -Vector3.UnitZ) < 1e-4f);
            Assert.Equal(-5f, prism.EvaluateDistanceAndGradient(new Vector3(175f, 30f, -0f), out _), 3);
            // exactly on a side face (port position): gradient is the inward face normal, not a normalised round-off vector
            Assert.Equal(0f, prism.EvaluateDistanceAndGradient(new Vector3(100f, 0f, 20f), out Vector3 gb), 4);
            Assert.True(Vector3.Distance(gb, Vector3.UnitY) < 1e-5f, $"boundary gradient {gb}");
            Assert.Equal(0f, prism.EvaluateDistanceAndGradient(new Vector3(60f, 100f, 20f), out gb), 4);
            Assert.True(Vector3.Distance(gb, -Vector3.UnitX) < 1e-5f, $"boundary gradient {gb}");
            // reversed winding gives the same field
            var rev = new KV.ExtrudedPolygonKeepIn(Vector3.Zero, KV.VascularFrame3.Identity, poly.Reverse().ToArray(), 0f, 40f);
            Assert.Equal(prism.EvaluateDistanceAndGradient(new Vector3(55f, 55f, 20f), out _), rev.EvaluateDistanceAndGradient(new Vector3(55f, 55f, 20f), out _), 4);
        }

        // ---------------------------------------------------------------- port opening rule (9.9 e)

        private static (KV.VascularProblemSpec Spec, KV.VascularTopologyGraph Graph) TiltedBoreCase(float tiltDeg, float bendDeg, float portOffsetMm)
        {
            var keep = new KV.AxisAlignedBoxKeepIn(new Vector3(0f, -30f, 0f), new Vector3(100f, 30f, 40f));
            float a = tiltDeg * MathF.PI / 180f;
            Vector3 t = new(MathF.Sin(a), 0f, MathF.Cos(a));
            Vector3 pIn = new(30f, 0f, -portOffsetMm);
            var inlet = new KV.VascularPort("in", pIn, t, 3f, 1f, 4f);
            var outlet = new KV.VascularPort("out", new Vector3(100f, 0f, 20f), -Vector3.UnitX, 3f, 1f, 3f);
            var pts = new List<Vector3>();
            Vector3 cur = pIn, dir = t;
            for (float s = 0f; s < 25f; s += 0.25f)
            {
                pts.Add(cur);
                if (s >= 1f && s < 4f && bendDeg != 0f)
                {
                    float b = (tiltDeg + bendDeg) * MathF.PI / 180f;   // rotates the bore towards the floor between s = 1 and 4 mm
                    dir = new Vector3(MathF.Sin(b), 0f, MathF.Cos(b));
                }
                else if (s >= 4f) dir = t;
                cur += 0.25f * dir;
            }
            Vector3 end = outlet.Position;
            for (int k = 1; k <= 200; k++) pts.Add(Vector3.Lerp(cur, end, k / 200f));
            var radii = Enumerable.Repeat(3f, pts.Count).ToArray();
            var fades = Enumerable.Repeat(1f, pts.Count).ToArray();
            var nodes = new[]
            {
                new KV.VascularGraphNode(0, KV.VascularNodeKind.Inlet, pIn, t, 0, 1f, new[] { 0 }),
                new KV.VascularGraphNode(1, KV.VascularNodeKind.Outlet, end, -Vector3.UnitX, 0, 1f, new[] { 0 })
            };
            var edge = new KV.VascularGraphEdge(0, 0, 1, 1f, 3f, 3f, 0f, pts, radii, fades);
            var spec = new KV.VascularProblemSpec("bore", new[] { inlet }, new[] { outlet }, keep, Array.Empty<KV.VascularObstacleSpec>(),
                Array.Empty<KV.ISdfCostModifier>(), KV.CrossSectionSpec.Create(KV.CrossSectionProfile.Circular, Vector3.UnitZ), _ => 1.8f,
                KV.VascularHardLimits.Default, Vector3.UnitZ);
            return (spec, new KV.VascularTopologyGraph(nodes, new[] { edge }, true));
        }

        private static float KeepInGate((KV.VascularProblemSpec Spec, KV.VascularTopologyGraph Graph) c)
            => KV.VascularQualityEvaluator.Evaluate(c.Graph, c.Spec).Gates.First(g => g.Name == "KeepInClearance").Value;

        [Fact]
        public void PortOpening_Credits_Only_The_Straight_Bore_Of_A_Tilted_Port()
        {
            // Bug: a port tilted by θ always failed KeepInClearance by R·sinθ at the opening (its own bore crosses the wall).
            Assert.True(KeepInGate(TiltedBoreCase(40f, 0f, 0f)) >= 0f, "straight tilted bore must pass");
            Assert.True(KeepInGate(TiltedBoreCase(0f, 0f, 0f)) >= 0f, "straight normal bore must pass");
            // Bending towards the wall inside the entry zone is a real violation and must still fail.
            Assert.True(KeepInGate(TiltedBoreCase(40f, 10f, 0f)) < -0.3f, "bore bent into the wall must fail");
            // A port placed 1 mm outside the keep-in earns no credit beyond the 0.05 mm position tolerance.
            Assert.True(KeepInGate(TiltedBoreCase(40f, 0f, 1f)) < -0.8f, "port outside the surface must fail");
            Assert.True(KeepInGate(TiltedBoreCase(0f, 0f, 1f)) < -0.8f, "normal port outside the surface must fail");

            var normal = KV.VascularPortOpening.Create(new KV.VascularPort("n", new Vector3(30f, 0f, 0f), Vector3.UnitZ, 3f), new KV.AxisAlignedBoxKeepIn(new Vector3(0f, -30f, 0f), new Vector3(100f, 30f, 40f)));
            Assert.Equal(0f, normal.Allowance(4.8f, 0.1f));
            Assert.Equal(0f, normal.FullEntryDepth(4.8f));
        }

        [Fact]
        public void PortOpening_Is_Exact_On_Curved_Walls()
        {
            // Bug: the planar formula R·sinθ − s·cosθ under-estimated the bore deficit on a sphere (normal turns along the bore).
            var sphere = new KV.SphereKeepIn(Vector3.Zero, 60f);
            Vector3 n = -Vector3.UnitZ, side = Vector3.UnitX;
            float a = 40f * MathF.PI / 180f;
            Vector3 t = MathF.Cos(a) * n + MathF.Sin(a) * side;
            var open = KV.VascularPortOpening.Create(new KV.VascularPort("p", new Vector3(0f, 0f, 60f), t, 3f), sphere);
            const float r = 4.8f;
            for (float s = 0f; s < 12f; s += 0.5f)
            {
                Vector3 q = open.Position + s * open.Tangent;
                float d = sphere.EvaluateDistanceAndGradient(q, out Vector3 gq);
                float dot = Vector3.Dot(gq, t), sinL = MathF.Sqrt(MathF.Max(0f, 1f - dot * dot));
                Assert.True(d - r * sinL + open.Allowance(r, s) >= 0f, $"straight bore on the sphere must pass at s={s}");
            }
            float planarEntry = r * MathF.Tan(a);
            Assert.True(open.FullEntryDepth(r) > planarEntry, "curved wall needs a longer straight bore than the planar R·tanθ");
        }

        // ---------------------------------------------------------------- K4: continuity of HydraulicBalanceGain at 0 (9.9, task 2)

        [Fact]
        public void PreBalancing_At_Gain_Zero_Equals_The_Gain_To_Zero_Limit()
        {
            // Bug: gain = 0 returned the synthesised graph untouched while every gain > 0 rebuilt the terminal radius profiles,
            // so dP jumped 16-23 % (Cv +0.18) between gain 0 and 0.0001 in the 41-point K4 sweep.
            var spec = VascularKernelTests.CreateBoxCoolingManifold1to6Spec();
            var graph = new KV.GeodesicBotTopologySynthesizer().Synthesize(spec, KV.VascularSynthesisOptions.Default, new KV.VascularGeodesicField(spec));
            var zero = KV.VascularHydraulics1D.ApplyPreBalancing(graph, spec, KV.VascularSynthesisOptions.Default with { HydraulicBalanceGain = 0f, ResidualThroatTilt = 0f });
            var tiny = KV.VascularHydraulics1D.ApplyPreBalancing(graph, spec, KV.VascularSynthesisOptions.Default with { HydraulicBalanceGain = 2e-5f, ResidualThroatTilt = 0f });
            for (int i = 0; i < graph.Edges.Count; i++)
                for (int k = 0; k < zero.Edges[i].RadiiMm.Count; k++)
                    Assert.True(MathF.Abs(zero.Edges[i].RadiiMm[k] - tiny.Edges[i].RadiiMm[k]) < 1e-3f, $"edge {i} sample {k}: {zero.Edges[i].RadiiMm[k]} vs {tiny.Edges[i].RadiiMm[k]}");
            // The pre-balanced 1D network itself must be continuous (this was the bug) ...
            float h0 = KV.VascularHydraulics1D.Evaluate(zero, spec).TotalPressureDropPa, h1 = KV.VascularHydraulics1D.Evaluate(tiny, spec).TotalPressureDropPa;
            Assert.True(MathF.Abs(h0 - h1) < 1e-3f * h1, $"1D dP of the pre-balanced graph {h0} vs {h1}");
            // ... and the full engine must not show a K4 jump (> 15 %). Tighter is not a property of the kernel: the spline optimizer
            // reacts to a 0.0002 mm radius change with up to ~4 % dP (another local minimum; same magnitude with the former
            // rebuild variant, plan 9.10), far below the 16-23 % step this test guards against.
            var n0 = KV.VascularEngine.Build(spec, KV.VascularSynthesisOptions.Default with { HydraulicBalanceGain = 0f, ResidualThroatTilt = 0f });
            var n1 = KV.VascularEngine.Build(spec, KV.VascularSynthesisOptions.Default with { HydraulicBalanceGain = 1e-4f, ResidualThroatTilt = 0f });
            Assert.True(MathF.Abs(n0.PredictedPressureDropPa - n1.PredictedPressureDropPa) < 0.15f * MathF.Min(n0.PredictedPressureDropPa, n1.PredictedPressureDropPa), $"dP {n0.PredictedPressureDropPa} vs {n1.PredictedPressureDropPa}");
        }

        // ---------------------------------------------------------------- multi-inlet (9.9 e)

        [Fact]
        public void MultiInlet_Never_Leaves_An_Inlet_Dead()
        {
            // Bug: nearest-source assignment gave all outlets to the near inlet, the far inlet was left unconnected.
            var s = new VascularScene3D("DeadInlet");
            s.SetBox(new Vector3(80f, 0f, 20f), new Vector3(80f, 40f, 20f), KV.VascularFrame3.Identity);
            s.Inlets.Add(new KV.VascularPort("A", new Vector3(0f, 0f, 20f), Vector3.UnitX, 4.5f, 3f, 4f));
            s.Inlets.Add(new KV.VascularPort("B", new Vector3(160f, 0f, 20f), -Vector3.UnitX, 4.5f, 3f, 4f));
            float[] xs = { 18f, 30f, 42f };
            foreach (float x in xs) foreach (float y in new[] { -18f, 18f })
                s.Outlets.Add(new KV.VascularPort($"o{s.Outlets.Count}", new Vector3(x, y, 0f), Vector3.UnitZ, 1.8f, 1f, 3f));
            var spec = s.ToSpec(KV.CrossSectionProfile.Circular);
            var net = KV.VascularEngine.Build(spec, VascularGenerality3DTests.BaseOptions);
            Assert.Null(VascularGenerality3DTests.Validate3D(net, spec));
            Assert.All(net.Graph.Nodes.Where(nd => nd.Kind == KV.VascularNodeKind.Inlet), nd => Assert.NotEmpty(nd.IncidentEdgeIds));
        }
    }
}
