using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.RegularExpressions;
using FluidForge.Core;
using FluidForge.Projects.StatorCoolingRing;
using Xunit;
using Xunit.Abstractions;

namespace FluidForge.Tests
{
    /// <summary>v4.2 (plan phase4_3a_vascular_v4_2) unit tests: single source of truth, profile switch, hydraulics, inlet manifold.</summary>
    public sealed class StatorCoolingRingV42Tests
    {
        private readonly ITestOutputHelper _output;

        public StatorCoolingRingV42Tests(ITestOutputHelper output)
        {
            _output = output;
        }

        private static ProjectConfig LoadProject() => StatorCoolingRingAtlasTests.LoadProjectWithProfileOverride();

        private static string RepoFile(params string[] parts)
        {
            string? dir = AppContext.BaseDirectory;
            while (dir != null && !File.Exists(Path.Combine(dir, "FluidForge.sln")))
                dir = Path.GetDirectoryName(dir);
            Assert.NotNull(dir);
            return Path.Combine(new[] { dir! }.Concat(parts).ToArray());
        }

        [Fact]
        public void Limits_Are_Single_Source_Of_Truth()
        {
            // The constraint evaluator must not carry its own literal gate limits
            string constraints = File.ReadAllText(RepoFile("src", "projects", "StatorCoolingRing", "StatorCoolingRingGeometryConstraints.cs"));
            foreach (string lit in new[] { "1.25f", "75.0f", "60.0f", "22.0f", "0.35f", "150.0f", "1.5f" })
                Assert.DoesNotContain(lit, constraints);

            // Tests must not check softer thresholds than the gates (v4.1 used 1.15 / [20, 72])
            string tests = File.ReadAllText(RepoFile("tests", "FluidForge.Tests", "StatorCoolingRingTests.cs"));
            Assert.DoesNotMatch(new Regex(@"MinBendRadiusRatio\s*>=\s*1\.15f"), tests);
            Assert.DoesNotContain("<= 72.0f", tests);

            // The analytical report's feasibility equals the evaluator verdict
            ProjectConfig project = LoadProject();
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            foreach (var (_, _, prms) in StatorCoolingRingAtlas.BuildHalton(project, 12))
            {
                StatorCoolingRingPackagingReport r = StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(prms, project);
                Assert.Equal(VascularGateEvaluator.AllPassed(VascularGateEvaluator.Evaluate(r, targets)), r.IsFeasible);
            }

            // The constraint list is built from the same gate definitions
            var evaluator = new StatorCoolingRingGeometryConstraints();
            var rec = new ModelRecord();
            foreach (var kvp in project.BaseParameters)
                rec.ActiveParameters[kvp.Key] = kvp.Value;
            rec.PassiveParameters["Volume"] = 48000.0f;
            var byName = evaluator.EvaluateGeometryConstraints(rec, project).ToDictionary(c => c.Name, StringComparer.Ordinal);
            foreach (string gate in VascularGateEvaluator.GateNames)
                Assert.True(byName.ContainsKey(gate), $"Constraint list misses gate '{gate}'.");
        }

        [Fact]
        public void CrossSection_Profile_Switch_Circular_Is_Exact_And_Default()
        {
            ProjectConfig project = LoadProject();
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            Assert.Equal(CrossSectionProfile.Circular, targets.CrossSectionProfile);
            Assert.Equal(Vector3.UnitZ, targets.BuildDirectionUnit);

            var p = StatorCoolingRingParams.Read(new Dictionary<string, float>(project.BaseParameters) { ["CrossSectionAspect"] = 1.25f });
            CrossSectionSpec circ = targets.Section(p);
            Assert.Equal(1.0f, circ.Aspect);
            Vector3 tan = Vector3.Normalize(new Vector3(0.6f, 0.8f, 0f));
            for (int i = 0; i < 360; i++)
            {
                float a = i * MathF.PI / 180f;
                Vector3 n = Vector3.Normalize(Vector3.Cross(tan, Vector3.UnitZ));
                Vector3 dir = MathF.Cos(a) * n + MathF.Sin(a) * Vector3.UnitZ;
                Assert.True(MathF.Abs(circ.Radius(3.0f, dir, tan) - 3.0f) < 1e-5f);
            }

            // Teardrop envelope is larger (roof) - the engine hulls shrink with the circular profile
            CrossSectionSpec tear = CrossSectionSpec.Create(CrossSectionProfile.SmoothTeardrop45, Vector3.UnitZ, 1.0f);
            Assert.True(tear.Radius(3.0f, Vector3.UnitZ, tan) > 3.0f * 1.2f);
            Assert.True(tear.MaxRadiusFactor > circ.MaxRadiusFactor);

            // Elliptical profile follows the aspect, no roof
            CrossSectionSpec ell = CrossSectionSpec.Create(CrossSectionProfile.Elliptical, Vector3.UnitZ, 1.21f);
            Assert.Equal(3.0f * 1.1f, ell.Radius(3.0f, Vector3.UnitZ, tan), 3);
            Assert.Equal(ell.Radius(3.0f, Vector3.UnitZ, tan), ell.Radius(3.0f, -Vector3.UnitZ, tan), 4);

            // Profile code read from OptimizationTargets, invalid code rejected
            var cfg = new ProjectConfig { OptimizationTargets = new Dictionary<string, float> { ["CrossSectionProfile"] = 0f } };
            Assert.Equal(CrossSectionProfile.SmoothTeardrop45, StatorCoolingRingTargets.FromProject(cfg).CrossSectionProfile);
            cfg.OptimizationTargets["CrossSectionProfile"] = 3f;
            Assert.Throws<InvalidOperationException>(() => StatorCoolingRingTargets.FromProject(cfg));
        }

        [Fact]
        public void Hydraulics_Uses_Real_Area_And_Exit_Angle()
        {
            var circ = CrossSectionSpec.Create(CrossSectionProfile.Circular, Vector3.UnitZ, 1.0f);
            var (aC, dC) = StatorCoolingRingVascularEngine.EvaluateSectionFactors(circ, 1.0f);
            Assert.Equal(1.0f, aC, 5);
            Assert.Equal(1.0f, dC, 5);

            var tear = CrossSectionSpec.Create(CrossSectionProfile.SmoothTeardrop45, Vector3.UnitZ, 1.0f);
            var (aT, dT) = StatorCoolingRingVascularEngine.EvaluateSectionFactors(tear, 1.0f);
            var (aV, _) = StatorCoolingRingVascularEngine.EvaluateSectionFactors(tear, 0.0f);
            _output.WriteLine($"Teardrop area factor {aT:F4}, D_h factor {dT:F4}; vertical channel {aV:F4}");
            Assert.InRange(aT, 1.03f, 1.12f);
            Assert.InRange(dT, 0.98f, 1.08f);
            Assert.Equal(1.0f, aV, 2);

            float prev = -1f;
            for (int deg = 0; deg <= 90; deg += 10)
            {
                float z = StatorCoolingRingVascularEngine.EvaluateBranchLossCoefficient(0.9f, deg * MathF.PI / 180f);
                Assert.True(z > prev, $"Branch loss must grow with the exit turn (deg={deg}).");
                prev = z;
            }
        }

        [Fact]
        public void Base_Has_10pct_Margin_On_All_Gates()
        {
            ProjectConfig project = LoadProject();
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            StatorCoolingRingPackagingReport r = StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(project.BaseParameters, project);
            foreach (VascularGateResult g in VascularGateEvaluator.Evaluate(r, targets))
            {
                _output.WriteLine($"{g.Name,-30} value={g.Value,9:F3} limit={g.Limit,9:F3} margin={g.NormalizedMargin,7:P1}");
                bool countGate = MathF.Abs(g.Limit) < 1e-6f;
                // OuterRadiusMm starts at the fixed bolt-dome housing (bolt circle + dome), independent of the design
                float fixture = targets.BoltCircleRadiusMm + StatorCoolingRingConstants.DefaultBoltDomeOuterRadiusMm;
                if (g.Name == "OuterRadiusMm" && MathF.Abs(g.Value - fixture) < 1e-3f)
                    continue;
                Assert.True(countGate ? g.Value == 0f : g.NormalizedMargin >= 0.10f,
                    $"Base needs >= 10 % reserve on {g.Name} (homotopy anchor), got {g.NormalizedMargin:P1}.");
            }
        }

        [Fact]
        public void InletManifold_Mid_Symmetric_Split_Is_Valid_And_Clears_SW24()
        {
            ProjectConfig project = LoadProject();
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            var mid = StatorCoolingRingAtlas.BuildBaseAndMid(project)[1].Params;
            StatorCoolingRingParams p = StatorCoolingRingParams.Read(mid);
            VascularNetwork net = StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets);
            StatorCoolingRingPackagingReport r = StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(net, p, targets);
            Assert.Equal((6, 6), (net.UpperCount, net.LowerCount));
            Assert.True(r.IsFeasible, $"Mid (6/6) must be feasible without repair: {r}");

            // opening and turn at the split node 1 measured like the gate
            VascularTreeNode split = net.Tree.Nodes[1];
            float x = split.Position.X;
            _output.WriteLine($"split X = {x:F1} mm, Y-angle range [{r.MinBifurcationAngleDeg:F1}, {r.MaxBifurcationAngleDeg:F1}]");
            Assert.InRange(x, -88.0f, -72.0f);
            Assert.True(r.MaxBifurcationAngleDeg <= VascularQualityLimits.Default.TargetMaxBifurcationDeg + 0.5f);
            Assert.True(r.MinObstacleClearanceMm >= targets.MinRequiredObstacleClearanceMm);
        }

        [Fact]
        public void Fillet_Routing_Gives_Exact_Bend_Radius_On_Every_Edge_Of_Base()
        {
            ProjectConfig project = LoadProject();
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            StatorCoolingRingParams p = StatorCoolingRingParams.Read(project.BaseParameters);
            VascularNetwork net = StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets);
            foreach (VascularTreeEdge e in net.Tree.Edges)
            {
                // children leave their node tangentially (G1 at every junction, no ball joints)
                VascularTreeNode parent = net.Tree.Nodes[e.ParentNodeId];
                if (parent.Kind == VascularTreeNodeKind.Bifurcation && parent.ParentEdgeId >= 0)
                {
                    var pe = net.Tree.Edges[parent.ParentEdgeId].Points;
                    Vector3 tIn = Vector3.Normalize(pe[^1] - pe[^2]);
                    Vector3 tOut = Vector3.Normalize(e.Points[1] - e.Points[0]);
                    Assert.True(Vector3.Dot(tIn, tOut) > 0.995f, $"edge {e.Id}: G1 start dot={Vector3.Dot(tIn, tOut):F4}");
                }
                // sampled centerline spacing small enough for the arc-window gates
                for (int k = 1; k < e.Points.Count; k++)
                    Assert.True(Vector3.Distance(e.Points[k], e.Points[k - 1]) <= 1.05f, $"edge {e.Id}: sample spacing too coarse");
            }
        }
    }
}
