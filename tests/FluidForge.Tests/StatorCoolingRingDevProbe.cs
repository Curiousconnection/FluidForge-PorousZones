using System;
using System.Linq;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Projects.StatorCoolingRing;
using Xunit;
using Xunit.Abstractions;

namespace FluidForge.Tests
{
    [Trait("Category", "Atlas")]
    public sealed class StatorCoolingRingDevProbe
    {
        private readonly ITestOutputHelper _o;
        public StatorCoolingRingDevProbe(ITestOutputHelper o) { _o = o; }

        internal static (string Name, System.Collections.Generic.Dictionary<string, float> Params)[] Showcases(ProjectConfig project)
        {
            var mid = StatorCoolingRingAtlas.BuildBaseAndMid(project)[1].Params;
            return new[]
            {
                ("Base", new System.Collections.Generic.Dictionary<string, float>(project.BaseParameters)),
                ("Mid", mid),
                ("HighBundling_Asym4_8", new System.Collections.Generic.Dictionary<string, float>(project.BaseParameters)
                    { ["BranchingAlpha"] = 0.25f, ["UpperLowerSplitBias"] = 0.52f, ["TargetBranchAngleDeg"] = 36.0f, ["MurrayExponent"] = 2.30f }),
                ("DirectShortPaths_AlphaHigh", new System.Collections.Generic.Dictionary<string, float>(project.BaseParameters)
                    { ["BranchingAlpha"] = 0.92f, ["PathBalanceWeight"] = 0.00f, ["UpperLowerSplitBias"] = 0.28f, ["TargetBranchAngleDeg"] = 44.0f }),
                ("BalancedLongShort_BetaHigh", new System.Collections.Generic.Dictionary<string, float>(project.BaseParameters)
                    { ["PathBalanceWeight"] = 0.85f, ["BranchingAlpha"] = 0.65f, ["HydraulicBalanceGain"] = 0.80f })
            };
        }

        [Fact]
        public void Probe_ExportShowcases()
        {
            ProjectConfig project = StatorCoolingRingAtlasTests.LoadProjectWithProfileOverride();
            var targets = StatorCoolingRingTargets.FromProject(project);
            string dir = System.IO.Path.Combine(StatorCoolingRingAtlas.ResultsRoot, "dev_export");
            System.IO.Directory.CreateDirectory(dir);
            var extra = Environment.GetEnvironmentVariable("FF_PROBE_HALTON");
            var list = Showcases(project).ToList();
            if (!string.IsNullOrEmpty(extra))
            {
                var hal = StatorCoolingRingAtlas.BuildHalton(project, 2000);
                foreach (var tok in extra.Split(','))
                {
                    int idx = int.Parse(tok);
                    list.Add(($"Halton{idx}", hal[idx].Params));
                }
            }
            foreach (var (name, prms) in list)
            {
                var p = StatorCoolingRingParams.Read(prms);
                StatorCoolingRingVascularEngine.SetRouterDebug(Environment.GetEnvironmentVariable("FF_PROBE_PLAN") == "1");
                var build = Environment.GetEnvironmentVariable("FF_PROBE_RAW") == "1"
                    ? new VascularBuildResult(StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets),
                        StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets), p, targets), 0, "", "", 0f)
                    : StatorCoolingRingVascularEngine.BuildValidatedNetwork(p, targets);
                string dbg = StatorCoolingRingVascularEngine.GetRouterDebug();
                if (dbg.Length > 0) _o.WriteLine(dbg);
                var rep = build.Report;
                var gates = VascularGateEvaluator.Evaluate(rep, targets);
                string fails = string.Join(" ", gates.Where(g => !g.Passed).Select(g => $"{g.Name}={g.Value:F2}"));
                _o.WriteLine($"{name}: feasible={rep.IsFeasible} stage={build.RepairStage} U/L={build.Network.UpperCount}/{build.Network.LowerCount} " +
                             $"bend={rep.MinBendRadiusRatio:F2} Y=[{rep.MinBifurcationAngleDeg:F1},{rep.MaxBifurcationAngleDeg:F1}] turn={rep.MaxJunctionTurnAngleDeg:F1} " +
                             $"gap={rep.MinUnbundledGapMm:F2} ex={rep.MaxExcessTurnAngleDeg:F1} tau={rep.MaxNormalizedTortuosity:F2} H={rep.TotalHeightMm:F1} " +
                             $"in={rep.InnerRadiusMm:F1} obs={rep.MinObstacleClearanceMm:F2} bolt={rep.MinBoltClearanceMm:F2} | FAILS: {fails} | loc={rep.Locations}");
                var sb = new System.Text.StringBuilder("edge,parent,child,k,x,y,z,r\n");
                foreach (var e in build.Network.Tree.Edges)
                    for (int k = 0; k < e.Points.Count; k++)
                        sb.Append(System.FormattableString.Invariant($"{e.Id},{e.ParentNodeId},{e.ChildNodeId},{k},{e.Points[k].X:F3},{e.Points[k].Y:F3},{e.Points[k].Z:F3},{e.Radii[k]:F3}\n"));
                System.IO.File.WriteAllText(System.IO.Path.Combine(dir, name + ".csv"), sb.ToString());
                if (Environment.GetEnvironmentVariable("FF_PROBE_GAPS") == "1")
                    DumpGaps(build.Network, p, targets);
            }
        }

        private void DumpGaps(VascularNetwork net, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
        {
            var t = net.Tree;
            int n = t.Edges.Count;
            var arcs = new float[n][]; var lens = new float[n];
            for (int i = 0; i < n; i++)
            {
                var pts = t.Edges[i].Points; arcs[i] = new float[pts.Count];
                for (int k = 1; k < pts.Count; k++) arcs[i][k] = arcs[i][k - 1] + Vector3.Distance(pts[k], pts[k - 1]);
                lens[i] = arcs[i][^1];
            }
            float W(float r) => StatorCoolingRingVascularEngine.EvaluateLocalWallThicknessMm(r, targets);
            var worst = new System.Collections.Generic.Dictionary<(int, int), (float gap, float aA, float aB)>();
            for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
            {
                var ea = t.Edges[i]; var eb = t.Edges[j];
                bool shareParent = ea.ParentNodeId == eb.ParentNodeId;
                bool pcAB = ea.ChildNodeId == eb.ParentNodeId, pcBA = eb.ChildNodeId == ea.ParentNodeId;
                float crotch = 0f;
                if (shareParent)
                {
                    float rMinEff = p.MinBendRadiusRatio * 2f * MathF.Min(ea.MurrayRadiusMm, eb.MurrayRadiusMm);
                    float rSum = ea.MurrayRadiusMm + eb.MurrayRadiusMm;
                    float rtSum = rSum + W(ea.MurrayRadiusMm) + W(eb.MurrayRadiusMm);
                    crotch = MathF.Max(2.5f * rSum, 1.25f * MathF.Sqrt(2f * rMinEff * rtSum));
                }
                float thAB = pcAB ? MathF.PI * MathF.Max(ea.MurrayRadiusMm + W(ea.MurrayRadiusMm), 5f) : 0f;
                float thBA = pcBA ? MathF.PI * MathF.Max(eb.MurrayRadiusMm + W(eb.MurrayRadiusMm), 5f) : 0f;
                for (int sa = 0; sa < ea.Points.Count - 1; sa++)
                for (int sb = 0; sb < eb.Points.Count - 1; sb++)
                {
                    float aA = 0.5f * (arcs[i][sa] + arcs[i][sa + 1]), aB = 0.5f * (arcs[j][sb] + arcs[j][sb + 1]);
                    if (shareParent && MathF.Max(aA, aB) <= crotch) continue;
                    if (ea.ChildNodeId == eb.ChildNodeId && MathF.Max(lens[i] - aA, lens[j] - aB) <= 10f) continue;
                    if (pcAB && (lens[i] - aA + aB) <= thAB) continue;
                    if (pcBA && (aA + lens[j] - aB) <= thBA) continue;
                    float d = Seg(ea.Points[sa], ea.Points[sa + 1], eb.Points[sb], eb.Points[sb + 1]);
                    float g = d - 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]) - 0.5f * (eb.Radii[sb] + eb.Radii[sb + 1]);
                    if (g < 1.5f && (!worst.TryGetValue((i, j), out var w) || g < w.gap)) worst[(i, j)] = (g, aA, aB);
                }
            }
            foreach (var kv in worst.OrderBy(k => k.Value.gap))
                _o.WriteLine($"   GAP e{kv.Key.Item1}({t.Edges[kv.Key.Item1].ParentNodeId}->{t.Edges[kv.Key.Item1].ChildNodeId},L={lens[kv.Key.Item1]:F0}) @{kv.Value.aA:F1} vs e{kv.Key.Item2}({t.Edges[kv.Key.Item2].ParentNodeId}->{t.Edges[kv.Key.Item2].ChildNodeId},L={lens[kv.Key.Item2]:F0}) @{kv.Value.aB:F1}: gap={kv.Value.gap:F2}");
        }

        private static float Seg(Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2)
        {
            Vector3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
            float a = Vector3.Dot(d1, d1), e = Vector3.Dot(d2, d2), f = Vector3.Dot(d2, r);
            float s = 0f, tt = 0f;
            if (a > 1e-8f && e > 1e-8f)
            {
                float c = Vector3.Dot(d1, r), b = Vector3.Dot(d1, d2), den = a * e - b * b;
                s = den != 0f ? Math.Clamp((b * f - c * e) / den, 0f, 1f) : 0f;
                tt = (b * s + f) / e;
                if (tt < 0f) { tt = 0f; s = Math.Clamp(-c / a, 0f, 1f); }
                else if (tt > 1f) { tt = 1f; s = Math.Clamp((b - c) / a, 0f, 1f); }
            }
            return Vector3.Distance(p1 + s * d1, p2 + tt * d2);
        }

        [Fact]
        public void Probe_Topologies()
        {
            ProjectConfig project = StatorCoolingRingAtlasTests.LoadProjectWithProfileOverride();
            var targets = StatorCoolingRingTargets.FromProject(project);
            var samples = StatorCoolingRingAtlas.BuildBaseAndMid(project);
            samples.AddRange(StatorCoolingRingAtlas.BuildHalton(project, 200));
            var groups = samples.Select(s => (s, net: StatorCoolingRingVascularEngine.BuildVascularNetwork(StatorCoolingRingParams.Read(s.Params), targets)))
                .GroupBy(x => StatorCoolingRingAtlas.TopologySignature(x.net)).OrderByDescending(g => g.Count());
            foreach (var g in groups)
            {
                var (s, net) = g.First();
                _o.WriteLine($"{g.Count(),4}x {g.Key}  (e.g. {s.Set}{s.Index}: U/L={net.UpperCount}/{net.LowerCount})");
            }
            var bm = samples.Take(2).Select(s => StatorCoolingRingVascularEngine.BuildVascularNetwork(StatorCoolingRingParams.Read(s.Params), targets)).ToArray();
            foreach (var net in bm)
            {
                _o.WriteLine("--- nodes");
                foreach (var n in net.Tree.Nodes)
                {
                    float th = MathF.Atan2(n.Position.Y, n.Position.X) * 180f / MathF.PI;
                    float rho = MathF.Sqrt(n.Position.X * n.Position.X + n.Position.Y * n.Position.Y);
                    _o.WriteLine($"n{n.Id} {n.Kind} out={n.OutletIndex} th={th:F1} rho={rho:F1} z={n.Position.Z:F1} children=[{string.Join(",", n.ChildEdgeIds.Select(e => net.Tree.Edges[e].ChildNodeId))}]");
                }
            }
        }
    }
}
