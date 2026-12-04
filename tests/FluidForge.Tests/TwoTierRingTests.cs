using System;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using FluidForge.Kernels.Vascular;
using FluidForge.Projects.TwoTierRing;
using FluidForge.Projects.TwoTierRingReference;
using Xunit;
using Xunit.Abstractions;

namespace FluidForge.Tests
{
    /// <summary>Show case project <c>TwoTierRing</c> (plan phase4_8, A4/A5) and its comparison part.</summary>
    public sealed class TwoTierRingTests
    {
        private readonly ITestOutputHelper _output;

        public TwoTierRingTests(ITestOutputHelper output) => _output = output;

        private static float Halton(int i, int b)
        {
            float f = 1f, r = 0f;
            for (; i > 0; i /= b) { f /= b; r += f * (i % b); }
            return r;
        }

        private static JsonObject ReadJson(string project, string relativeFile)
        {
            string dir = AppContext.BaseDirectory;
            while (!File.Exists(Path.Combine(dir, "FluidForge.sln"))) dir = Directory.GetParent(dir)!.FullName;
            string projectDir = Path.Combine(dir, "src", "projects", project);
            if (!Directory.Exists(projectDir))
                projectDir = ArchiveProjectPaths.ResolveArchivedProjectDirectory(project);
            return (JsonObject)JsonNode.Parse(File.ReadAllText(Path.Combine(projectDir, relativeFile)),
                documentOptions: new JsonDocumentOptions { CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true })!;
        }

        [Fact]
        public void Layout_Has_Twenty_Outlets_The_Upper_Ones_Horizontal_And_None_Above_The_Inlet()
        {
            VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(null);
            Assert.Equal(20, spec.Outlets.Count);
            var upper = spec.Outlets.Skip(10).ToList();
            for (int i = 0; i < upper.Count; i++)
            {
                Vector3 outward = -Vector3.Normalize(upper[i].InwardTangent);
                Assert.Equal(0f, outward.Z, 4);
                float deg = MathF.Atan2(upper[i].Position.Y, upper[i].Position.X) * 180f / MathF.PI;
                Assert.True(MathF.Abs(deg) < 155f, $"upper outlet at {deg} deg is above the inlet");
            }
            Assert.All(spec.Outlets.Take(10), p => Assert.Equal(1f, Vector3.Normalize(p.InwardTangent).Z, 4));
        }

        [Theory]
        [InlineData("TwoTierRing")]
        [InlineData("TwoTierRingReference")]
        public void Fluid_Of_The_1D_Calculation_Matches_The_Cfd_Settings(string project)
        {
            JsonObject o = ReadJson(project, Path.Combine("solvers", "openfoam.json"));
            Assert.Equal(TwoTierRingProblem.Fluid.DensityKgM3, o["Density"]!.GetValue<float>(), 3);
            Assert.Equal(TwoTierRingProblem.Fluid.DynamicViscosityPaS, o["DynamicViscosity"]!.GetValue<float>(), 7);
            Assert.Equal(TwoTierRingProblem.Fluid.TotalVolumeFlowM3s, o["InletVolumetricFlowRate"]!.GetValue<float>(), 7);
            foreach (string key in new[] { "BaseCellSizeMm", "SurfaceRefinementLevelMax", "BoundaryLayerLayers", "TargetYPlus", "CellsPerCharacteristicLength" })
                Assert.False(o.ContainsKey(key), $"{key}: the mesh must come from the preset");
        }

        [Fact]
        public void Base_Is_Feasible_And_The_Parameter_Space_Is_Almost_Completely_Feasible()
        {
            JsonObject p = ReadJson("TwoTierRing", "project.json");
            var baseP = p["BaseParameters"]!.AsObject().ToDictionary(k => k.Key, k => k.Value!.GetValue<float>());
            var bounds = p["ParameterBounds"]!.AsObject().ToDictionary(k => k.Key, k => (Min: k.Value!["Min"]!.GetValue<float>(), Max: k.Value!["Max"]!.GetValue<float>()));
            VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(null);
            Assert.True(VascularEngine.Build(spec, TwoTierRingProblem.ToOptions(baseP), null, TwoTierRingProblem.Fluid).Quality.IsFeasible);

            int[] primes = { 2, 3, 5, 7, 11, 13, 17, 19, 23 };
            const int N = 60;
            var ok = new bool[N];
            Parallel.For(0, N, i =>
            {
                var d = TwoTierRingProblem.DnaParameterNames
                    .Select((n, k) => (n, v: bounds[n].Min + (bounds[n].Max - bounds[n].Min) * Halton(i + 1, primes[k])))
                    .ToDictionary(t => t.n, t => t.v);
                ok[i] = VascularEngine.Build(spec, TwoTierRingProblem.ToOptions(d), null, TwoTierRingProblem.Fluid).Quality.IsFeasible;
            });
            _output.WriteLine($"feasible {ok.Count(v => v)}/{N}");
            Assert.True(ok.Count(v => v) >= 0.88 * N); // invalid designs are rejected before meshing; thick trunks (MurrayExponent 1.9) cost a few percent
        }

        [Fact]
        public void Reference_Graph_Reaches_All_Outlets_And_Respects_Obstacles_And_Build_Space()
        {
            VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(null);
            VascularTopologyGraph g = TwoTierRingReferenceGraph.Build(spec, TwoTierRingLayout.Default);
            Assert.Equal(20, g.Nodes.Count(n => n.Kind == VascularNodeKind.Outlet));
            VascularHydraulicResult h = VascularHydraulics1D.Evaluate(g, spec, TwoTierRingProblem.Fluid);
            VascularQualityReport q = VascularQualityEvaluator.Evaluate(g, spec);
            _output.WriteLine($"dP {h.TotalPressureDropPa:F0} Pa Cv {h.FlowImbalanceCv:F3} converged {h.Converged}; "
                + string.Join(", ", q.Gates.Where(x => !x.Passed).Select(x => $"{x.Name} {x.Value:F2} at {x.Location}")));
            Assert.Equal(20, h.OutletFlowsM3s.Length);
            Assert.All(h.OutletFlowsM3s, f => Assert.True(f > 0f));
            foreach (string gate in new[] { "ObstacleClearance", "KeepInClearance" })
                Assert.True(q.Gates.First(x => x.Name == gate).Passed, gate);
            Assert.True(g.IsTree);
        }

        [Theory]
        [InlineData(4f)]
        [InlineData(5f)]
        [InlineData(6.5f)]
        [InlineData(6.8f)]
        public void Reference_Fits_For_Every_Ring_Diameter_Of_The_Comparison(float ringRadius)
        {
            foreach (bool rib in new[] { true, false })
            {
                TwoTierRingLayout layout = TwoTierRingLayout.Default with { HasRib = rib };
                VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(null, layout);
                VascularTopologyGraph g = TwoTierRingReferenceGraph.Build(spec, layout, ringRadius: ringRadius);
                VascularQualityReport q = VascularQualityEvaluator.Evaluate(g, spec);
                VascularHydraulicResult h = VascularHydraulics1D.Evaluate(g, spec, TwoTierRingProblem.Fluid);
                _output.WriteLine($"rib {rib} d {2f * ringRadius}: dP {h.TotalPressureDropPa:F0} Cv {h.FlowImbalanceCv:F3} V {q.EstimatedFluidVolumeMm3 / 1000f:F1}; " + string.Join(", ", q.Gates.Where(x => !x.Passed).Select(x => $"{x.Name} {x.Value:F2} at {x.Location}")));
                foreach (string gate in new[] { "ObstacleClearance", "KeepInClearance" })
                    Assert.True(q.Gates.First(x => x.Name == gate).Passed, gate);
            }
        }

        [Fact]
        public void All_Outlet_Bores_Have_Exactly_The_Port_Radius_And_Throttles_Sit_Upstream()
        {
            JsonObject p = ReadJson("TwoTierRing", "project.json");
            var baseP = p["BaseParameters"]!.AsObject().ToDictionary(k => k.Key, k => k.Value!.GetValue<float>());
            VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(null);
            VascularNetwork net = VascularEngine.Build(spec, TwoTierRingProblem.ToOptions(baseP), null, TwoTierRingProblem.Fluid);
            int throttled = 0;
            foreach (VascularGraphEdge e in net.Graph.Edges.Where(e => net.Graph.Nodes.First(n => n.Id == e.EndNodeId).Kind == VascularNodeKind.Outlet))
            {
                float s = 0f;
                for (int k = e.Points.Count - 1; k > 0 && s < TwoTierRingLayout.Default.OutletBoreLength - 0.6f; k--)
                {
                    Assert.Equal(TwoTierRingLayout.Default.OutletRadius, e.RadiiMm[k], 3);
                    s += System.Numerics.Vector3.Distance(e.Points[k], e.Points[k - 1]);
                }
                if (e.RadiiMm.Min() < 0.95f * TwoTierRingLayout.Default.OutletRadius) throttled++;
            }
            Assert.True(throttled > 0);
        }
    }
}
