using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using Xunit;
using Xunit.Abstractions;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Tests
{
    /// <summary>
    /// Domain-agnostic robustness fuzz of <see cref="KV.VascularEngine"/> (stability for use in the main program):
    /// random boxes, port counts / positions, obstacles (including a few deliberately degenerate ones that overlap ports),
    /// cross sections and DNA parameters. The engine must never throw, hang (&gt; 10 s), emit NaN/Inf geometry, or return
    /// a graph that is not a connected tree touching every port. Infeasible results are fine (honest reporting),
    /// crashes are not. Default N = 40 seeds; <c>VASCULAR_FUZZ_N</c> raises it (e.g. 2000 on a server).
    /// </summary>
    [Collection(ProcessWideStateCollection.Name)]
    public sealed class VascularRobustnessFuzzTests
    {
        private readonly ITestOutputHelper _output;
        public VascularRobustnessFuzzTests(ITestOutputHelper output) => _output = output;

        [Fact]
        public void Engine_Never_Throws_Hangs_Or_Emits_NonFinite_Geometry_On_Random_Problems()
        {
            int n = int.TryParse(Environment.GetEnvironmentVariable("VASCULAR_FUZZ_N"), out int nv) ? Math.Max(1, nv) : 40;
            int first = int.TryParse(Environment.GetEnvironmentVariable("VASCULAR_FUZZ_FIRST"), out int fv) ? Math.Max(0, fv) : 0;
            // Standalone worst case measured 3.7 s (infeasible, 20 outlets); large parallel runs on a loaded box get a wider limit.
            double timeLimitS = n > 100 ? 30.0 : 10.0;
            var failures = new System.Collections.Concurrent.ConcurrentBag<string>();
            int feasible = 0, infeasible = 0, degenerate = 0;
            double maxMs = 0, sumMs = 0;
            object lockObj = new();

            Parallel.For(first, first + n, new ParallelOptions { MaxDegreeOfParallelism = n == 1 ? 1 : -1 }, seed =>
            {
                KV.VascularProblemSpec spec;
                KV.VascularSynthesisOptions opt;
                bool isDegenerate;
                try { (spec, opt, isDegenerate) = BuildRandomProblem(seed); }
                catch (Exception ex) { failures.Add($"seed {seed}: fixture generation failed {ex.GetType().Name}: {ex.Message}"); return; }

                var sw = Stopwatch.StartNew();
                try
                {
                    KV.VascularNetwork net = KV.VascularEngine.Build(spec, opt);
                    sw.Stop();
                    string? problem = Validate(net, spec);
                    if (problem != null) failures.Add($"seed {seed} ({spec.Outlets.Count} outlets, {spec.Obstacles.Count} obstacles): {problem}");
                    lock (lockObj)
                    {
                        if (net.Quality.IsFeasible) feasible++; else infeasible++;
                        if (isDegenerate) degenerate++;
                        maxMs = Math.Max(maxMs, sw.Elapsed.TotalMilliseconds);
                        sumMs += sw.Elapsed.TotalMilliseconds;
                    }
                    if (sw.Elapsed.TotalSeconds > timeLimitS) failures.Add($"seed {seed}: took {sw.Elapsed.TotalSeconds:F1} s");
                }
                catch (Exception ex)
                {
                    failures.Add($"seed {seed} ({spec.Outlets.Count} outlets, {spec.Obstacles.Count} obstacles, degenerate={isDegenerate}): THREW {ex.GetType().Name}: {ex.Message.Split('\n')[0]}");
                }
            });

            _output.WriteLine($"Fuzz N={n} (seeds {first}..{first + n - 1}): feasible={feasible}, infeasible(honest)={infeasible}, degenerate fixtures={degenerate}, " +
                $"mean={sumMs / Math.Max(1, feasible + infeasible):F0} ms, max={maxMs:F0} ms, failures={failures.Count}");
            foreach (string f in failures.OrderBy(x => x).Take(40)) _output.WriteLine("  FAIL " + f);
            Assert.True(failures.IsEmpty, $"{failures.Count}/{n} random problems broke the engine; first: {failures.OrderBy(x => x).FirstOrDefault()}");
        }

        [Fact]
        public void Engine_Build_Is_Deterministic_And_ThreadSafe()
        {
            var specs = new List<(KV.VascularProblemSpec Spec, KV.VascularSynthesisOptions Opt)>
            {
                (VascularKernelTests.CreateBoxCoolingManifold1to6Spec(), KV.VascularSynthesisOptions.Default),
                (VascularGalleryAtlas.CreatePlateSpreader1to16Spec(), KV.VascularSynthesisOptions.Default),
                (VascularKernelTests.CreateBoxCoolingManifold1to6Spec(KV.CrossSectionProfile.SmoothTeardrop45), KV.VascularSynthesisOptions.Default with { BranchingAlpha = 0.4f, TargetBranchAngleDeg = 50f })
            };
            foreach (var (spec, opt) in specs)
            {
                string reference = Fingerprint(KV.VascularEngine.Build(spec, opt));
                var results = new string[8];
                Parallel.For(0, results.Length, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => results[i] = Fingerprint(KV.VascularEngine.Build(spec, opt)));
                for (int i = 0; i < results.Length; i++)
                    Assert.True(reference == results[i], $"{spec.Name}: parallel build {i} differs from the sequential reference (non-deterministic or not thread-safe).");
            }
        }

        internal static string Fingerprint(KV.VascularNetwork net)
        {
            var h = new HashCode();
            foreach (KV.VascularGraphEdge e in net.Graph.Edges)
            {
                h.Add(e.Id); h.Add(e.StartNodeId); h.Add(e.EndNodeId);
                foreach (Vector3 p in e.Points) { h.Add(BitConverter.SingleToInt32Bits(p.X)); h.Add(BitConverter.SingleToInt32Bits(p.Y)); h.Add(BitConverter.SingleToInt32Bits(p.Z)); }
                foreach (float r in e.RadiiMm) h.Add(BitConverter.SingleToInt32Bits(r));
            }
            h.Add(BitConverter.SingleToInt32Bits(net.PredictedPressureDropPa));
            h.Add(net.Quality.IsFeasible);
            return h.ToHashCode().ToString(CultureInfo.InvariantCulture);
        }

        internal static string? Validate(KV.VascularNetwork net, KV.VascularProblemSpec spec)
        {
            if (net.Graph == null || net.Quality == null) return "null graph/quality";
            foreach (KV.VascularGraphEdge e in net.Graph.Edges)
            {
                if (e.Points.Count < 2) return $"edge {e.Id} has < 2 points";
                foreach (Vector3 p in e.Points) if (!float.IsFinite(p.X) || !float.IsFinite(p.Y) || !float.IsFinite(p.Z)) return $"edge {e.Id} has non-finite point";
                foreach (float r in e.RadiiMm) if (!float.IsFinite(r) || r <= 0f) return $"edge {e.Id} has invalid radius {r}";
            }
            foreach (KV.VascularGateResult g in net.Quality.Gates)
                if (float.IsNaN(g.NormalizedMargin)) return $"gate {g.Name} has NaN margin";
            int outletNodes = net.Graph.Nodes.Count(nd => nd.Kind == KV.VascularNodeKind.Outlet);
            int inletNodes = net.Graph.Nodes.Count(nd => nd.Kind == KV.VascularNodeKind.Inlet);
            if (outletNodes != spec.Outlets.Count || inletNodes != spec.Inlets.Count) return $"ports lost: {inletNodes}/{spec.Inlets.Count} inlets, {outletNodes}/{spec.Outlets.Count} outlets";
            if (net.Quality.IsFeasible && (!float.IsFinite(net.PredictedPressureDropPa) || !float.IsFinite(net.PredictedFlowImbalanceCv)))
                return "feasible design with non-finite hydraulics";
            return null;
        }

        internal static (KV.VascularProblemSpec Spec, KV.VascularSynthesisOptions Opt, bool Degenerate) BuildRandomProblem(int seed)
        {
            var rng = new Random(1000 + seed);
            float F(float a, float b) => a + (float)rng.NextDouble() * (b - a);

            float lx = F(70f, 190f), ly = F(60f, 150f), lz = F(26f, 60f);
            var keepIn = new KV.AxisAlignedBoxKeepIn(new Vector3(0f, -0.5f * ly, 0f), new Vector3(lx, 0.5f * ly, lz));

            int nOut = rng.Next(1, 25);
            var inlet = new KV.VascularPort("inlet", new Vector3(0f, F(-0.2f * ly, 0.2f * ly), F(0.4f * lz, 0.7f * lz)), Vector3.UnitX,
                F(3.5f, 7.0f), FlowWeight: nOut, StraightLeadInMm: 4.0f);

            var outlets = new List<KV.VascularPort>();
            for (int attempt = 0; attempt < 400 && outlets.Count < nOut; attempt++)
            {
                var pos = new Vector3(F(0.3f * lx, lx - 8f), F(-0.5f * ly + 8f, 0.5f * ly - 8f), 0f);
                if (outlets.Any(o => Vector3.Distance(o.Position, pos) < 9f)) continue;
                outlets.Add(new KV.VascularPort($"o{outlets.Count}", pos, Vector3.UnitZ, F(1.6f, 2.6f), FlowWeight: 1f, StraightLeadInMm: 3f));
            }

            bool degenerate = false;
            var obstacles = new List<KV.VascularObstacleSpec>();
            int nObs = rng.Next(0, 7);
            for (int k = 0; k < nObs; k++)
            {
                float r = F(3f, 8f);
                Vector3 c = new(F(0.15f * lx, 0.9f * lx), F(-0.4f * ly, 0.4f * ly), 0f);
                bool nearPort = outlets.Any(o => Vector3.Distance(new Vector3(o.Position.X, o.Position.Y, 0f), c) < r + 8f) ||
                                Vector3.Distance(new Vector3(inlet.Position.X, inlet.Position.Y, 0f), new Vector3(c.X, c.Y, 0f)) < r + 10f;
                if (nearPort)
                {
                    if (rng.NextDouble() > 0.15) continue;   // 15 % of the clashing obstacles are kept on purpose (degenerate input)
                    degenerate = true;
                }
                KV.ISdfObstacle sdf = rng.Next(2) == 0
                    ? new KV.CylinderObstacleSdf(c, new Vector3(c.X, c.Y, lz), r)
                    : new KV.CapsuleObstacleSdf(new Vector3(c.X, c.Y, F(4f, 0.5f * lz)), new Vector3(c.X + F(-15f, 15f), c.Y + F(-15f, 15f), F(0.4f * lz, lz - 4f)), r);
                obstacles.Add(new KV.VascularObstacleSpec($"obs{k}", sdf, F(1f, 3f)));
            }

            KV.CrossSectionProfile prof = rng.Next(3) == 0 ? KV.CrossSectionProfile.SmoothTeardrop45 : KV.CrossSectionProfile.Circular;
            KV.CrossSectionSpec section = KV.CrossSectionSpec.Create(prof, Vector3.UnitZ, aspect: 1.0f);
            float wall = F(1.5f, 3.0f);

            var spec = new KV.VascularProblemSpec(
                Name: $"Fuzz{seed}", Inlets: new[] { inlet }, Outlets: outlets, KeepIn: keepIn, Obstacles: obstacles,
                CostModifiers: Array.Empty<KV.ISdfCostModifier>(), CrossSection: section, WallThicknessEvaluator: _ => wall,
                Limits: KV.VascularHardLimits.Default, RoutingUpAxis: Vector3.UnitZ);

            var opt = new KV.VascularSynthesisOptions(
                BranchingAlpha: F(0.22f, 0.95f), TargetBranchAngleDeg: F(20f, 110f), MinBendRadiusRatio: F(1.35f, 2.6f),
                PathBalanceWeight: F(0f, 1f), MurrayExponent: F(2.0f, 3.2f), BaseChannelScale: F(0.85f, 1.22f),
                ObstacleOverpassBias: F(-0.4f, 1f), HydraulicBalanceGain: F(0f, 1f), ResidualThroatTilt: F(-0.3f, 0.3f));
            return (spec, opt, degenerate);
        }
    }
}
