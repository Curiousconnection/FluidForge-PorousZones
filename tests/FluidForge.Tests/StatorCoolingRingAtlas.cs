using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using System.Threading.Tasks;
using FluidForge.Core;
using FluidForge.Projects.StatorCoolingRing;

namespace FluidForge.Tests
{
    /// <summary>
    /// v4.2 feasibility atlas (plan B0): deterministic Halton / hypercube-corner / random sampling of the active
    /// StatorCoolingRing design space, evaluated through exactly the same gate list as the pre-CFD constraint.
    /// </summary>
    internal static class StatorCoolingRingAtlas
    {
        private static readonly int[] Primes = { 2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41 };

        internal sealed record AtlasRow(
            string Set,
            int Index,
            Dictionary<string, float> Parameters,
            StatorCoolingRingPackagingReport Report,
            VascularGateResult[] Gates,
            bool IsFeasible,
            string FirstFail,
            string WorstGate,
            float WorstMargin,
            string WorstSite,
            double RuntimeMs,
            int UpperCount,
            int LowerCount,
            int RepairStage,
            string ReasonCode,
            string TopologySignature = "",
            float TotalLengthMm = 0f,
            float MeanJunctionDistanceMm = 0f,
            float SpreadMm = 0f);

        /// <summary>Radical-inverse Halton point <paramref name="index"/> (1-based, skip 0) in dimension <paramref name="dim"/>.</summary>
        internal static double Halton(int index, int dim)
        {
            int b = Primes[dim];
            double f = 1.0, r = 0.0;
            int i = index;
            while (i > 0)
            {
                f /= b;
                r += f * (i % b);
                i /= b;
            }
            return r;
        }

        internal static List<(string Set, int Index, Dictionary<string, float> Params)> BuildHalton(
            ProjectConfig project, int count, int skip = 20)
        {
            string[] names = project.ParameterBounds.Keys.ToArray();
            var list = new List<(string, int, Dictionary<string, float>)>(count);
            for (int k = 0; k < count; k++)
            {
                var prms = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
                for (int d = 0; d < names.Length; d++)
                {
                    var b = project.ParameterBounds[names[d]];
                    prms[names[d]] = b.Min + (float)Halton(k + skip + 1, d) * (b.Max - b.Min);
                }
                list.Add(("Halton", k, prms));
            }
            return list;
        }

        internal static List<(string Set, int Index, Dictionary<string, float> Params)> BuildCorners(ProjectConfig project)
        {
            string[] names = project.ParameterBounds.Keys.ToArray();
            int n = 1 << names.Length;
            var list = new List<(string, int, Dictionary<string, float>)>(n);
            for (int mask = 0; mask < n; mask++)
            {
                var prms = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
                for (int d = 0; d < names.Length; d++)
                {
                    var b = project.ParameterBounds[names[d]];
                    prms[names[d]] = ((mask >> d) & 1) == 1 ? b.Max : b.Min;
                }
                list.Add(("Corner", mask, prms));
            }
            return list;
        }

        internal static List<(string Set, int Index, Dictionary<string, float> Params)> BuildRandom(
            ProjectConfig project, int count, int seed)
        {
            var rng = new Random(seed);
            var list = new List<(string, int, Dictionary<string, float>)>(count);
            for (int k = 0; k < count; k++)
            {
                var prms = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
                foreach (var (name, b) in project.ParameterBounds)
                    prms[name] = b.Min + (float)rng.NextDouble() * (b.Max - b.Min);
                list.Add(("Random", k, prms));
            }
            return list;
        }

        internal static List<(string Set, int Index, Dictionary<string, float> Params)> BuildBaseAndMid(ProjectConfig project)
        {
            var mid = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
            foreach (var (name, b) in project.ParameterBounds)
                mid[name] = 0.5f * (b.Min + b.Max);
            return new List<(string, int, Dictionary<string, float>)>
            {
                ("Base", 0, new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal)),
                ("Mid", 0, mid)
            };
        }

        [ThreadStatic]
        private static StatorCoolingRingParams? s_homotopyBase;

        internal static StatorCoolingRingParams? HomotopyBase;

        internal static AtlasRow[] Evaluate(
            ProjectConfig project,
            IReadOnlyList<(string Set, int Index, Dictionary<string, float> Params)> samples,
            int maxDegreeOfParallelism = -1)
        {
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            // JIT warmup
            _ = StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(project.BaseParameters, project);

            var rows = new AtlasRow[samples.Count];
            var options = new ParallelOptions
            {
                MaxDegreeOfParallelism = maxDegreeOfParallelism > 0 ? maxDegreeOfParallelism : Environment.ProcessorCount
            };
            Parallel.For(0, samples.Count, options, i =>
            {
                var (set, index, prms) = samples[i];
                s_homotopyBase = HomotopyBase;
                rows[i] = EvaluateOne(set, index, prms, targets);
            });
            return rows;
        }

        internal static AtlasRow EvaluateOne(
            string set, int index, Dictionary<string, float> prms, StatorCoolingRingTargets targets)
        {
            var sw = Stopwatch.StartNew();
            StatorCoolingRingParams p = StatorCoolingRingParams.Read(prms);
            VascularBuildResult build = StatorCoolingRingVascularEngine.BuildValidatedNetwork(p, targets, s_homotopyBase);
            sw.Stop();

            VascularGateResult[] gates = VascularGateEvaluator.Evaluate(build.Report, targets);
            bool feasible = VascularGateEvaluator.AllPassed(gates);
            string firstFail = gates.FirstOrDefault(g => !g.Passed).Name ?? "";
            VascularGateResult worst = VascularGateEvaluator.Worst(gates)!.Value;
            string site = feasible ? "" : ClassifySite(worst.Name, build.Network, build.Report);

            return new AtlasRow(
                set, index, prms, build.Report, gates, feasible, firstFail,
                feasible ? "" : worst.Name, worst.NormalizedMargin, site, sw.Elapsed.TotalMilliseconds,
                build.Network.UpperCount, build.Network.LowerCount, build.RepairStage,
                build.RepairStage == 0 ? build.ReasonCode : build.ReasonCode + "|raw:" + build.RawReasonCode,
                TopologySignature(build.Network), TotalLength(build.Network), MeanJunctionDistance(build.Network),
                build.Network.MeanPairwiseCenterlineSpreadMm);
        }

        internal static string TopologySignature(VascularNetwork net)
        {
            VascularTree t = net.Tree;
            string Sig(int nodeId)
            {
                VascularTreeNode n = t.Nodes[nodeId];
                if (n.Kind == VascularTreeNodeKind.OutletTerminal)
                    return n.OutletIndex.ToString(CultureInfo.InvariantCulture);
                var parts = n.ChildEdgeIds.Select(e => Sig(t.Edges[e].ChildNodeId)).OrderBy(x => x, StringComparer.Ordinal);
                return "(" + string.Join(",", parts) + ")";
            }
            return Sig(0);
        }

        internal static float TotalLength(VascularNetwork net)
        {
            float sum = 0f;
            foreach (VascularTreeEdge e in net.Tree.Edges)
                for (int k = 1; k < e.Points.Count; k++)
                    sum += Vector3.Distance(e.Points[k], e.Points[k - 1]);
            return sum;
        }

        internal static float MeanJunctionDistance(VascularNetwork net)
        {
            Vector3 inlet = net.Tree.Nodes[0].Position;
            var bifs = net.Tree.Nodes.Where(n => n.Kind == VascularTreeNodeKind.Bifurcation && n.Id > 1).ToList();
            return bifs.Count == 0 ? 0f : bifs.Average(n => Vector3.Distance(n.Position, inlet));
        }

        internal static string DiversitySummary(IReadOnlyList<AtlasRow> rows)
        {
            static double Std(IEnumerable<double> v)
            {
                var a = v.ToArray();
                if (a.Length < 2) return 0;
                double m = a.Average();
                return Math.Sqrt(a.Sum(x => (x - m) * (x - m)) / (a.Length - 1));
            }
            int topo = rows.Select(r => r.TopologySignature).Distinct(StringComparer.Ordinal).Count();
            return string.Create(CultureInfo.InvariantCulture,
                $"  Diversity (N={rows.Count}): topologies={topo}, std(TotalLength)={Std(rows.Select(r => (double)r.TotalLengthMm)):F2} mm, " +
                $"std(MaxHeight)={Std(rows.Select(r => (double)r.Report.TotalHeightMm)):F2} mm, " +
                $"std(MeanJunctionDist)={Std(rows.Select(r => (double)r.MeanJunctionDistanceMm)):F2} mm, " +
                $"mean(Spread)={rows.Average(r => r.SpreadMm):F2} mm, std(Spread)={Std(rows.Select(r => (double)r.SpreadMm)):F2} mm");
        }

        internal static string ClassifySite(string gate, VascularNetwork net, in StatorCoolingRingPackagingReport rep)
        {
            VascularDefectLocations loc = rep.Locations;
            string NodeSite(int nodeId) => nodeId == 1 ? "InletSplit" : nodeId >= 0 ? "InnerJunction" : "Unknown";

            switch (gate)
            {
                case "MaxBifurcationAngleDeg": return NodeSite(loc.WorstMaxBifurcationNodeId);
                case "MinBifurcationAngleDeg": return NodeSite(loc.WorstMinBifurcationNodeId);
                case "MaxJunctionTurnAngleDeg": return NodeSite(loc.WorstJunctionTurnNodeId);
                case "MinBendRadiusRatio":
                {
                    if (loc.WorstBendJunctionNodeId >= 0)
                        return NodeSite(loc.WorstBendJunctionNodeId) + "Transition";
                    return EdgeArcSite(net, loc.WorstBendEdgeId, loc.WorstBendArcMm);
                }
                case "MaxExcessTurnAngleDeg":
                case "MaxNormalizedTortuosity":
                    return loc.WorstExcessTurnEdgeId == 0 ? "RootEdge" : "Edge";
                case "SelfIntersectionCount":
                case "UnintendedCrossOrMergeCount":
                case "SliverGapCount":
                case "MinUnbundledGapMm":
                    return loc.WorstGapEdgeA == loc.WorstGapEdgeB ? "SameEdge" : "EdgePair";
                case "MinObstacleClearanceMm":
                    return loc.WorstObstacleEdgeId == 0 ? "RootEdge" : "Edge";
                default:
                    return "Global";
            }
        }

        private static string EdgeArcSite(VascularNetwork net, int edgeId, float arcMm)
        {
            if (edgeId < 0 || edgeId >= net.Tree.Edges.Count)
                return "Unknown";
            if (edgeId == 0)
                return "RootEdge";
            VascularTreeEdge e = net.Tree.Edges[edgeId];
            float total = 0f;
            for (int k = 1; k < e.Points.Count; k++)
                total += Vector3.Distance(e.Points[k], e.Points[k - 1]);
            bool terminal = net.Tree.Nodes[e.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
            float d = 2.0f * e.MurrayRadiusMm;
            if (arcMm <= MathF.Max(3.0f * d, 8.0f))
                return "JunctionExit";
            if (terminal && total - arcMm <= 18.0f)
                return "LandingArc";
            return "EdgeInterior";
        }

        internal static string ResultsRoot
        {
            get
            {
                string? dir = AppContext.BaseDirectory;
                while (dir != null && !File.Exists(Path.Combine(dir, "FluidForge.sln")))
                    dir = Path.GetDirectoryName(dir);
                return Path.Combine(dir ?? Directory.GetCurrentDirectory(), "results", "StatorCoolingRing_v4_2_atlas");
            }
        }

        internal static string WriteCsv(string label, string fileName, IReadOnlyList<AtlasRow> rows, IReadOnlyList<string> paramNames)
        {
            string dir = Path.Combine(ResultsRoot, label);
            Directory.CreateDirectory(dir);
            string path = Path.Combine(dir, fileName);
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.Append("Set,Index");
            foreach (string n in paramNames) sb.Append(',').Append(n);
            foreach (string g in VascularGateEvaluator.GateNames) sb.Append(",V_").Append(g);
            foreach (string g in VascularGateEvaluator.GateNames) sb.Append(",M_").Append(g);
            sb.Append(",IsFeasible,FirstFail,WorstGate,WorstMargin,WorstSite,BendEdge,BendArcMm,BendJunctionNode,MaxBifNode,TurnNode,ExTurnEdge,GapEdgeA,GapEdgeB,ObsEdge,RuntimeMs,UpperCount,LowerCount,RepairStage,ReasonCode\n");
            foreach (AtlasRow r in rows)
            {
                sb.Append(r.Set).Append(',').Append(r.Index);
                foreach (string n in paramNames) sb.Append(',').Append(r.Parameters[n].ToString("G6", ci));
                foreach (VascularGateResult g in r.Gates) sb.Append(',').Append(g.Value.ToString("G6", ci));
                foreach (VascularGateResult g in r.Gates) sb.Append(',').Append(g.NormalizedMargin.ToString("G6", ci));
                VascularDefectLocations l = r.Report.Locations;
                sb.Append(',').Append(r.IsFeasible ? 1 : 0)
                  .Append(',').Append(r.FirstFail)
                  .Append(',').Append(r.WorstGate)
                  .Append(',').Append(r.WorstMargin.ToString("G6", ci))
                  .Append(',').Append(r.WorstSite)
                  .Append(',').Append(l.WorstBendEdgeId)
                  .Append(',').Append(l.WorstBendArcMm.ToString("G5", ci))
                  .Append(',').Append(l.WorstBendJunctionNodeId)
                  .Append(',').Append(l.WorstMaxBifurcationNodeId)
                  .Append(',').Append(l.WorstJunctionTurnNodeId)
                  .Append(',').Append(l.WorstExcessTurnEdgeId)
                  .Append(',').Append(l.WorstGapEdgeA)
                  .Append(',').Append(l.WorstGapEdgeB)
                  .Append(',').Append(l.WorstObstacleEdgeId)
                  .Append(',').Append(r.RuntimeMs.ToString("F2", ci))
                  .Append(',').Append(r.UpperCount)
                  .Append(',').Append(r.LowerCount)
                  .Append(',').Append(r.RepairStage)
                  .Append(',').Append(r.ReasonCode)
                  .Append('\n');
            }
            File.WriteAllText(path, sb.ToString());
            return path;
        }

        internal static string Summarize(string title, IReadOnlyList<AtlasRow> rows)
        {
            int n = rows.Count;
            int feasibleRaw = rows.Count(r => r.IsFeasible && r.RepairStage == 0);
            int feasible = rows.Count(r => r.IsFeasible && r.RepairStage <= 3);
            int net = rows.Count(r => r.IsFeasible);
            var sb = new StringBuilder();
            sb.AppendLine(CultureInfo.InvariantCulture,
                $"{title}: N={n}, G0 raw={feasibleRaw} ({100.0 * feasibleRaw / Math.Max(1, n):F2} %), " +
                $"G1 ladder 1-3={feasible} ({100.0 * feasible / Math.Max(1, n):F2} %), with homotopy={net} ({100.0 * net / Math.Max(1, n):F2} %)");

            var times = rows.Select(r => r.RuntimeMs).OrderBy(t => t).ToArray();
            if (times.Length > 0)
            {
                double P(double q) => times[Math.Min(times.Length - 1, (int)Math.Floor(q * (times.Length - 1)))];
                sb.AppendLine(CultureInfo.InvariantCulture,
                    $"  Runtime: mean={times.Average():F1} ms, p95={P(0.95):F1} ms, p99.9={P(0.999):F1} ms (parallel load)");
            }

            sb.AppendLine("  Gate failures (any violation, count / share):");
            foreach (string g in VascularGateEvaluator.GateNames)
            {
                int c = rows.Count(r => r.Gates.Any(x => x.Name == g && !x.Passed));
                if (c > 0)
                    sb.AppendLine(CultureInfo.InvariantCulture, $"    {g,-30} {c,5}  ({100.0 * c / n:F2} %)");
            }
            sb.AppendLine("  Worst gate @ site (infeasible only):");
            foreach (var grp in rows.Where(r => !r.IsFeasible)
                         .GroupBy(r => $"{r.WorstGate}@{r.WorstSite}")
                         .OrderByDescending(g => g.Count()))
            {
                sb.AppendLine(CultureInfo.InvariantCulture, $"    {grp.Key,-44} {grp.Count(),5}  ({100.0 * grp.Count() / n:F2} %)");
            }
            var stages = rows.GroupBy(r => r.RepairStage).OrderBy(g => g.Key);
            sb.Append("  Repair stages: ");
            foreach (var st in stages)
                sb.Append(CultureInfo.InvariantCulture, $"[{st.Key}: {st.Count()} total, {st.Count(r => r.IsFeasible)} feasible] ");
            sb.AppendLine();
            return sb.ToString();
        }
    }
}
