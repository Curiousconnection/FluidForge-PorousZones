using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Runtime.ExceptionServices;
using System.Text;
using System.Text.Json;
using System.Threading.Tasks;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk;
using FluidForge.Kernels.PicoGk.InternalFlow;
using FluidForge.Projects.StatorCoolingRing;
using PicoGK;
using Xunit;
using Xunit.Abstractions;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Tests
{
    /// <summary>
    /// Twin feasibility atlas (StatorCoolingRing 10D/11D + BoxCoolingManifold1to6 Circular/SmoothTeardrop45)
    /// and visual preview exporter for FluidForge Vascular v5 (Phase V.6b).
    /// Opt-in via <c>RUN_VASCULAR_V5_ATLAS=1</c> so standard <c>dotnet test</c> runs remain fast.
    /// </summary>
    [Trait("Category", "AtlasV5")]
    [Collection(ProcessWideStateCollection.Name)]
    public sealed class VascularAtlasRunner
    {
        private readonly ITestOutputHelper _output;

        private static readonly int[] Primes = { 2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41 };

        // Box1to6 search box: single definition shared with the gallery atlas (see VascularGalleryAtlas.BoxAxes).
        private static readonly (string Name, float Min, float Max, float Base)[] BoxAxesCircular = VascularGalleryAtlas.BoxAxes;

        private static readonly (string Name, float Min, float Max, float Base)[] BoxAxesTeardrop =
            BoxAxesCircular.Concat(new[] { ("CrossSectionAspect", 0.80f, 1.25f, 1.00f) }).ToArray();

        public VascularAtlasRunner(ITestOutputHelper output)
        {
            _output = output;
        }

        [Fact]
        public void RunFullVascularV5AtlasAndPreviewExport()
        {
            if (!string.Equals(Environment.GetEnvironmentVariable("RUN_VASCULAR_V5_ATLAS"), "1", StringComparison.Ordinal))
            {
                _output.WriteLine("Skipped: set RUN_VASCULAR_V5_ATLAS=1 to run the full V.6b twin atlas & preview export.");
                return;
            }

            string outDir = ResolvePreviewOutputDirectory();
            Directory.CreateDirectory(outDir);

            // ------------------------------------------------------------------
            // 1. StatorCoolingRing — Circular (10D)
            // ------------------------------------------------------------------
            ProjectConfig statorCircProject = LoadStatorProject(CrossSectionProfile.Circular);
            StatorCoolingRingTargets statorCircTargets = StatorCoolingRingTargets.FromProject(statorCircProject);
            string[] statorCircNames = statorCircProject.ParameterBounds.Keys.ToArray();

            // JIT warmup (single-threaded)
            for (int w = 0; w < 3; w++)
                _ = StatorCoolingRingVascularEngine.BuildValidatedNetwork(
                    StatorCoolingRingParams.Read(statorCircProject.BaseParameters), statorCircTargets);

            // Single-threaded runtime benchmark on first 100 Halton points (true K6 single-core timing)
            var statorHalton2000 = StatorCoolingRingAtlas.BuildHalton(statorCircProject, 2000, skip: 20);
            double[] seqTimesMs = MeasureSequentialRuntimeMs(statorHalton2000.Take(100).ToList(), statorCircTargets);
            double seqMeanMs = seqTimesMs.Average();
            double seqP95Ms = Percentile(seqTimesMs, 0.95);

            var statorRandom200 = StatorCoolingRingAtlas.BuildRandom(statorCircProject, 200, seed: 42);
            var statorCorners1024 = StatorCoolingRingAtlas.BuildCorners(statorCircProject);
            var statorShowcases = BuildStatorShowcases(statorCircProject);

            var statorCircAllSamples = new List<(string Set, int Index, Dictionary<string, float> Params)>(
                statorHalton2000.Count + statorRandom200.Count + statorCorners1024.Count + statorShowcases.Count);
            statorCircAllSamples.AddRange(statorHalton2000);
            statorCircAllSamples.AddRange(statorRandom200);
            statorCircAllSamples.AddRange(statorCorners1024);
            statorCircAllSamples.AddRange(statorShowcases);

            StatorCoolingRingAtlas.HomotopyBase = null;
            StatorCoolingRingAtlas.AtlasRow[] statorCircRows = StatorCoolingRingAtlas.Evaluate(statorCircProject, statorCircAllSamples);

            var scHalton = statorCircRows.Where(r => r.Set == "Halton").ToArray();
            var scRandom = statorCircRows.Where(r => r.Set == "Random").ToArray();
            var scCorners = statorCircRows.Where(r => r.Set == "Corner").ToArray();
            var scShowcases = statorCircRows.Where(r => r.Set.StartsWith("Showcase_", StringComparison.Ordinal)).ToArray();

            WriteStatorAtlasCsv(Path.Combine(outDir, "stator_circular_atlas.csv"), statorCircRows, statorCircNames);

            // Export 5 Stator showcase centerlines (Circular)
            foreach (var (set, _, prms) in statorShowcases)
            {
                string shortName = set["Showcase_".Length..];
                VascularBuildResult build = StatorCoolingRingVascularEngine.BuildValidatedNetwork(
                    StatorCoolingRingParams.Read(prms), statorCircTargets);
                WriteStatorCenterlineCsv(Path.Combine(outDir, $"stator_{shortName}.csv"), build.Network);
            }

            // Parameter Sweeps (41 points / axis through Base and Mid)
            SweepSummary sweepSummary = RunStatorParameterSweeps(
                statorCircProject, statorCircTargets, Path.Combine(outDir, "stator_circular_sweeps.csv"));

            // K_DIV on Halton-200
            var scHalton200 = scHalton.Take(200).ToArray();
            var kDiv = new
            {
                SampleCount = scHalton200.Length,
                UniqueTopologies = scHalton200.Select(r => r.TopologySignature).Distinct(StringComparer.Ordinal).Count(),
                StdTotalLengthMm = StdDev(scHalton200.Select(r => (double)r.TotalLengthMm)),
                StdMeanBifDistMm = StdDev(scHalton200.Select(r => (double)r.MeanJunctionDistanceMm)),
                StdMeanSpreadMm = StdDev(scHalton200.Select(r => (double)r.SpreadMm)),
                MeanSpreadMm = scHalton200.Average(r => (double)r.SpreadMm)
            };

            // ------------------------------------------------------------------
            // 2. StatorCoolingRing — SmoothTeardrop45 (11D)
            // ------------------------------------------------------------------
            ProjectConfig statorTearProject = LoadStatorProject(CrossSectionProfile.SmoothTeardrop45);
            string[] statorTearNames = statorTearProject.ParameterBounds.Keys.ToArray();
            var statorTearHalton1000 = StatorCoolingRingAtlas.BuildHalton(statorTearProject, 1000, skip: 20);
            var statorTearShowcases = BuildStatorShowcases(statorTearProject);
            var statorTearAllSamples = new List<(string Set, int Index, Dictionary<string, float> Params)>(
                statorTearHalton1000.Count + statorTearShowcases.Count);
            statorTearAllSamples.AddRange(statorTearHalton1000);
            statorTearAllSamples.AddRange(statorTearShowcases);

            StatorCoolingRingAtlas.AtlasRow[] statorTearRows = StatorCoolingRingAtlas.Evaluate(statorTearProject, statorTearAllSamples);
            var stHalton = statorTearRows.Where(r => r.Set == "Halton").ToArray();
            var stShowcases = statorTearRows.Where(r => r.Set.StartsWith("Showcase_", StringComparison.Ordinal)).ToArray();

            WriteStatorAtlasCsv(Path.Combine(outDir, "stator_teardrop_atlas.csv"), statorTearRows, statorTearNames);

            // ------------------------------------------------------------------
            // 3. BoxCoolingManifold1to6 — Circular & SmoothTeardrop45
            // ------------------------------------------------------------------
            BoxAtlasRow[] boxCircRows = EvaluateBoxSuite(KV.CrossSectionProfile.Circular, BoxAxesCircular, 500, outDir, exportCenterlines: true);
            BoxAtlasRow[] boxTearRows = EvaluateBoxSuite(KV.CrossSectionProfile.SmoothTeardrop45, BoxAxesTeardrop, 500, outDir, exportCenterlines: false);

            WriteBoxAtlasCsv(Path.Combine(outDir, "box_circular_atlas.csv"), boxCircRows, BoxAxesCircular.Select(a => a.Name).ToArray());
            WriteBoxAtlasCsv(Path.Combine(outDir, "box_teardrop_atlas.csv"), boxTearRows, BoxAxesTeardrop.Select(a => a.Name).ToArray());

            var bcHalton = boxCircRows.Where(r => r.Set == "Halton").ToArray();
            var bcContrasts = boxCircRows.Where(r => r.Set != "Halton").ToArray();
            var btHalton = boxTearRows.Where(r => r.Set == "Halton").ToArray();
            var btContrasts = boxTearRows.Where(r => r.Set != "Halton").ToArray();

            // ------------------------------------------------------------------
            // 4. Perpendicular Voxel Cross-Section Proof (Circular & SmoothTeardrop45)
            // ------------------------------------------------------------------
            List<CrossSectionProofSummary> crossSectionProofs = ExportCrossSectionProofCsv(
                Path.Combine(outDir, "cross_section_proof_v5.csv"));

            // ------------------------------------------------------------------
            // 5. Write atlas_summary_v5.json & log complete measurement table
            // ------------------------------------------------------------------
            var summary = new
            {
                GeneratedUtc = DateTime.UtcNow.ToString("O", CultureInfo.InvariantCulture),
                StatorCircular = new
                {
                    Dimensions = statorCircNames.Length,
                    Halton2000 = SummarizeStatorSuite(scHalton),
                    Random200 = SummarizeStatorSuite(scRandom),
                    Corners1024 = SummarizeStatorSuite(scCorners),
                    Showcases = scShowcases.Select(r => new
                    {
                        Name = r.Set["Showcase_".Length..],
                        r.IsFeasible,
                        r.WorstGate,
                        r.WorstMargin,
                        r.TotalLengthMm,
                        r.Report.PredictedPressureDropPa,
                        r.Report.PredictedFlowImbalanceCv
                    }).ToArray(),
                    Deciles = ComputeStatorDeciles(scHalton, statorCircNames),
                    KDivHalton200 = kDiv,
                    KDivPassed = kDiv.StdTotalLengthMm >= 80.0 && kDiv.StdMeanBifDistMm >= 4.0 && kDiv.StdMeanSpreadMm >= 1.2,
                    Sweeps = sweepSummary,
                    RuntimeSequentialHalton100 = new
                    {
                        MeanMs = seqMeanMs,
                        P95Ms = seqP95Ms,
                        MaxMs = seqTimesMs.Max(),
                        PassedK6 = seqMeanMs < 100.0 && seqP95Ms < 250.0
                    }
                },
                StatorTeardrop45 = new
                {
                    Dimensions = statorTearNames.Length,
                    Halton1000 = SummarizeStatorSuite(stHalton),
                    Showcases = stShowcases.Select(r => new
                    {
                        Name = r.Set["Showcase_".Length..],
                        r.IsFeasible,
                        r.WorstGate,
                        r.WorstMargin,
                        r.TotalLengthMm,
                        r.Report.PredictedPressureDropPa,
                        r.Report.PredictedFlowImbalanceCv
                    }).ToArray(),
                    Deciles = ComputeStatorDeciles(stHalton, statorTearNames)
                },
                BoxCircular = new
                {
                    Dimensions = BoxAxesCircular.Length,
                    Halton500 = SummarizeBoxSuite(bcHalton),
                    Contrasts = bcContrasts.Select(r => new
                    {
                        Name = r.Set,
                        r.IsFeasible,
                        r.WorstGate,
                        r.WorstMargin,
                        r.TotalLengthMm,
                        r.PressureDropPa,
                        r.FlowImbalanceCv
                    }).ToArray()
                },
                BoxTeardrop45 = new
                {
                    Dimensions = BoxAxesTeardrop.Length,
                    Halton500 = SummarizeBoxSuite(btHalton),
                    Contrasts = btContrasts.Select(r => new
                    {
                        Name = r.Set,
                        r.IsFeasible,
                        r.WorstGate,
                        r.WorstMargin,
                        r.TotalLengthMm,
                        r.PressureDropPa,
                        r.FlowImbalanceCv
                    }).ToArray()
                },
                CrossSectionProof = crossSectionProofs
            };

            string jsonPath = Path.Combine(outDir, "atlas_summary_v5.json");
            File.WriteAllText(jsonPath, JsonSerializer.Serialize(summary, new JsonSerializerOptions { WriteIndented = true }));

            // Log concise measurement table
            double scRate = 100.0 * scHalton.Count(r => r.IsFeasible) / scHalton.Length;
            double scRandRate = 100.0 * scRandom.Count(r => r.IsFeasible) / scRandom.Length;
            double scCornRate = 100.0 * scCorners.Count(r => r.IsFeasible) / scCorners.Length;
            double stRate = 100.0 * stHalton.Count(r => r.IsFeasible) / stHalton.Length;
            double bcRate = 100.0 * bcHalton.Count(r => r.IsFeasible) / bcHalton.Length;
            double btRate = 100.0 * btHalton.Count(r => r.IsFeasible) / btHalton.Length;

            _output.WriteLine("=== V.6b Twin Atlas Summary ===");
            _output.WriteLine($"Output dir: {outDir}");
            _output.WriteLine($"Stator Circular  | Halton-2000: {scRate:F2}% ({scHalton.Count(r => r.IsFeasible)}/2000) | Random-200: {scRandRate:F2}% | Corners-1024: {scCornRate:F2}% | Showcases: {scShowcases.Count(r => r.IsFeasible)}/{scShowcases.Length}");
            _output.WriteLine($"Stator Teardrop  | Halton-1000: {stRate:F2}% ({stHalton.Count(r => r.IsFeasible)}/1000) | Showcases: {stShowcases.Count(r => r.IsFeasible)}/{stShowcases.Length}");
            _output.WriteLine($"Box Circular     | Halton-500 : {bcRate:F2}% ({bcHalton.Count(r => r.IsFeasible)}/500)  | Contrasts: {bcContrasts.Count(r => r.IsFeasible)}/{bcContrasts.Length}");
            _output.WriteLine($"Box Teardrop45   | Halton-500 : {btRate:F2}% ({btHalton.Count(r => r.IsFeasible)}/500)  | Contrasts: {btContrasts.Count(r => r.IsFeasible)}/{btContrasts.Length}");
            _output.WriteLine($"K3 K_DIV (H200)  | std(Len)={kDiv.StdTotalLengthMm:F2} mm (>=80), std(Bif)={kDiv.StdMeanBifDistMm:F2} mm (>=4), std(Spread)={kDiv.StdMeanSpreadMm:F2} mm (>=1.2), Topos={kDiv.UniqueTopologies}");
            _output.WriteLine($"K4 Sweeps        | Pass={sweepSummary.K4Pass} MaxJumps={sweepSummary.MaxJumpsPerSweep} (<=10), MaxMeanJump={sweepSummary.MaxMeanJumpPct:F1}% (<=20), Spikes={sweepSummary.TotalSpikes} (0), " +
                $"TopoJumps max={sweepSummary.MaxTopologyJumpsPerSweep}, SweepFeasible={sweepSummary.FeasibleRatePct:F2}%");
            _output.WriteLine($"K6 Runtime (seq) | Mean={seqMeanMs:F2} ms (<100), p95={seqP95Ms:F2} ms (<250), Max={seqTimesMs.Max():F2} ms");
            foreach (var cs in crossSectionProofs)
                _output.WriteLine($"K5 VoxelSlice    | {cs.Profile,-16} {cs.Probe,-20} RMS={cs.RmsMm:F4} mm ({cs.RmsVoxelRatio:F3}*vx), rays={cs.MatchedRays}/72");

            LogGateBreakdown("Stator Circular Halton-2000", scHalton);
            LogGateBreakdown("Stator Teardrop Halton-1000", stHalton);
            LogBoxGateBreakdown("Box Circular Halton-500", bcHalton);
            LogBoxGateBreakdown("Box Teardrop45 Halton-500", btHalton);
        }

        [Fact]
        public void DiagnoseFirst10FailedStatorHalton()
        {
            if (!string.Equals(Environment.GetEnvironmentVariable("RUN_VASCULAR_DIAG"), "1", StringComparison.Ordinal))
                return;

            ProjectConfig project = LoadStatorProject(CrossSectionProfile.Circular);
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            var samples = StatorCoolingRingAtlas.BuildHalton(project, 60, skip: 20);
            int shown = 0;
            foreach (var (_, k, prms) in samples)
            {
                StatorCoolingRingParams p = StatorCoolingRingParams.Read(prms);
                KV.VascularProblemSpec spec = StatorCoolingRingVascularEngine.BuildProblemSpec(p, targets);
                KV.VascularNetwork net = KV.VascularEngine.Build(spec, StatorCoolingRingVascularEngine.ToSynthesisOptions(p));
                if (net.Quality.IsFeasible) continue;

                // Classify whether MinBendRadiusRatio occurs at a junction or edge interior
                float edgeMinBend = ComputeEdgeOnlyMinBendRatio(net.Graph);
                string bendLoc = net.Quality.MinBendRadiusRatio < edgeMinBend - 1e-3f ? "JUNCTION" : "EDGE_INT";
                string fails = string.Join(",", net.Quality.Gates.Where(g => !g.Passed).Select(g => g.Name));
                _output.WriteLine(
                    $"H[{k:D2}] MinBend={net.Quality.MinBendRadiusRatio:F3} ({bendLoc}, edgeMin={edgeMinBend:F3}) | " +
                    $"MinGap={net.Quality.MinUnbundledGapMm:F2} (sliv={net.Quality.SliverGapCount}, cross={net.Quality.UnintendedCrossOrMergeCount}) | " +
                    $"KeepIn={net.Quality.MinKeepInClearanceMm:F2} | Turn={net.Quality.MaxJunctionTurnAngleDeg:F1} | Fails=[{fails}]");
                if (++shown >= 10) break;
            }
        }

        private static float ComputeEdgeOnlyMinBendRatio(KV.VascularTopologyGraph g)
        {
            float minR = float.MaxValue;
            foreach (KV.VascularGraphEdge e in g.Edges)
            {
                int n = e.Points.Count;
                if (n < 3) continue;
                float rNom = e.RadiiMm.Count > 0 ? e.RadiiMm[e.RadiiMm.Count / 2] : 0.5f * (e.StartRadiusMm + e.EndRadiusMm);
                float d = MathF.Max(1.0f, 2.0f * rNom);
                float win = Math.Clamp(0.40f * d, 1.5f, 3.0f);
                var arcs = new float[n];
                for (int i = 1; i < n; i++) arcs[i] = arcs[i - 1] + Vector3.Distance(e.Points[i - 1], e.Points[i]);
                for (int i = 1; i < n - 1; i++)
                {
                    if (arcs[i] < win || arcs[^1] - arcs[i] < win) continue;
                    Vector3 a = SampleAtArc(e.Points, arcs, arcs[i] - win);
                    Vector3 b = e.Points[i];
                    Vector3 c = SampleAtArc(e.Points, arcs, arcs[i] + win);
                    Vector3 u = b - a, v = c - b, w = c - a;
                    float area2 = Vector3.Cross(u, v).Length();
                    float rc = area2 > 1e-6f ? (u.Length() * v.Length() * w.Length()) / (2f * area2) : 1e5f;
                    minR = MathF.Min(minR, rc / d);
                }
            }
            return minR;
        }

        private static Vector3 SampleAtArc(IReadOnlyList<Vector3> pts, float[] arcs, float target)
        {
            int lo = 0, hi = arcs.Length - 1;
            while (lo + 1 < hi) { int mid = (lo + hi) >> 1; if (arcs[mid] <= target) lo = mid; else hi = mid; }
            float span = arcs[hi] - arcs[lo];
            return span > 1e-6f ? Vector3.Lerp(pts[lo], pts[hi], Math.Clamp((target - arcs[lo]) / span, 0f, 1f)) : pts[lo];
        }

        // ======================================================================
        // Stator Helpers
        // ======================================================================

        private static ProjectConfig LoadStatorProject(CrossSectionProfile profile)
        {
            string? dir = ProjectPaths.ResolveProjectDirectory("StatorCoolingRing");
            Assert.NotNull(dir);
            var def = new StatorCoolingRingProject();
            ProjectConfig project = JsonConfigLoader.Load(
                ProjectConfigDto.FromProjectConfig(def.CreateDefaults()),
                Path.Combine(dir!, ProjectPaths.ManifestFileName)).ToProjectConfig();

            float profVal = profile switch
            {
                CrossSectionProfile.SmoothTeardrop45 => 0f,
                CrossSectionProfile.Circular => 1f,
                _ => 2f
            };

            project.OptimizationTargets = new Dictionary<string, float>(project.OptimizationTargets, StringComparer.Ordinal)
            {
                ["CrossSectionProfile"] = profVal
            };

            if (profile != CrossSectionProfile.Circular)
            {
                var bounds = new Dictionary<string, (float Min, float Max)>(project.ParameterBounds, StringComparer.Ordinal)
                {
                    ["CrossSectionAspect"] = (0.80f, 1.25f)
                };
                project.ParameterBounds = bounds;

                var baseP = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal)
                {
                    ["CrossSectionAspect"] = 1.00f
                };
                project.BaseParameters = baseP;
            }

            return project;
        }

        private static List<(string Set, int Index, Dictionary<string, float> Params)> BuildStatorShowcases(ProjectConfig project)
        {
            var baseP = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
            var midP = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
            foreach (var (name, b) in project.ParameterBounds)
                midP[name] = 0.5f * (b.Min + b.Max);

            Dictionary<string, float> CloneWith(params (string K, float V)[] overrides)
            {
                var d = new Dictionary<string, float>(baseP, StringComparer.Ordinal);
                foreach (var (k, v) in overrides) d[k] = v;
                return d;
            }

            return new List<(string, int, Dictionary<string, float>)>
            {
                ("Showcase_Base", 0, baseP),
                ("Showcase_Mid", 1, midP),
                ("Showcase_HighBundling_Asym4_8", 2, CloneWith(("BranchingAlpha", 0.35f), ("UpperLowerSplitBias", 0.40f), ("TargetBranchAngleDeg", 60f))),
                ("Showcase_DirectShortPaths_AlphaHigh", 3, CloneWith(("BranchingAlpha", 0.88f), ("PathBalanceWeight", 0.05f), ("TargetBranchAngleDeg", 90f))),
                ("Showcase_BalancedLongShort_BetaHigh", 4, CloneWith(("BranchingAlpha", 0.62f), ("PathBalanceWeight", 0.85f), ("HydraulicBalanceGain", 0.85f)))
            };
        }

        private static double[] MeasureSequentialRuntimeMs(
            IReadOnlyList<(string Set, int Index, Dictionary<string, float> Params)> samples,
            StatorCoolingRingTargets targets)
        {
            var times = new double[samples.Count];
            for (int i = 0; i < samples.Count; i++)
            {
                var sw = Stopwatch.StartNew();
                StatorCoolingRingParams p = StatorCoolingRingParams.Read(samples[i].Params);
                _ = StatorCoolingRingVascularEngine.BuildValidatedNetwork(p, targets);
                sw.Stop();
                times[i] = sw.Elapsed.TotalMilliseconds;
            }
            return times;
        }

        // ------------------------------------------------------------------
        // K4 (plan section 7, redefined 28.11.2026): what BoTorch actually feels along a 41-point axis sweep.
        //   Jump  = relative pressure-drop step > 15 % between neighbouring feasible grid points
        //           (|dP_k - dP_k-1| / min(dP_k, dP_k-1)).
        //   Pass  = per sweep at most 10 jumps, mean jump height <= 20 %, no spike (a jump whose value returns to
        //           within 15 % of the pre-jump level within 2 grid points).
        //   Ordinal parameters (piecewise-constant response, >= 60 % identical neighbour values) are reported
        //   separately: they pass when every state change is at most one jump (jumps <= states - 1) and no spike.
        //   Topology-signature changes (old K4 metric) are still written as information.
        // ------------------------------------------------------------------
        internal const int K4SweepPoints = 41;
        internal const double K4JumpThreshold = 0.15, K4MaxMeanJump = 0.20;
        internal const int K4MaxJumps = 10, K4SpikeWindow = 2;

        internal sealed record K4Point(int Step, float Value, bool Feasible, float PressureDropPa, float Cv, string Signature, string WorstGate);

        internal sealed record K4SweepResult(string Domain, string Anchor, string Axis, int Points, int FeasibleCount, int FeasibilityFlips,
            int Jumps, double MeanJumpPct, double MaxJumpPct, int Spikes, int TopologyJumps, bool Ordinal, int States, bool Pass);

        private sealed record SweepSummary(string Domain, int TotalSweeps, bool K4Pass, int MaxJumpsPerSweep, double MaxMeanJumpPct, int TotalSpikes,
            int MaxTopologyJumpsPerSweep, double MeanTopologyJumpsPerSweep, double FeasibleRatePct, string[] OrdinalAxes, string[] FailingSweeps, K4SweepResult[] Axes);

        private static double RelStep(float a, float b) => Math.Abs(a - b) / Math.Max(1e-6, Math.Min(a, b));

        internal static K4SweepResult AnalyzeK4(string domain, string anchor, string axis, IReadOnlyList<K4Point> p, out bool[] isJump, out bool[] isSpike)
        {
            int n = p.Count;
            isJump = new bool[n]; isSpike = new bool[n];
            bool Ok(int k) => p[k].Feasible && float.IsFinite(p[k].PressureDropPa) && p[k].PressureDropPa > 0f;
            int feas = 0, flips = 0, topo = 0, validPairs = 0, identical = 0, changes = 0;
            var steps = new List<double>();
            for (int k = 0; k < n; k++)
            {
                if (p[k].Feasible) feas++;
                if (k == 0) continue;
                if (p[k].Feasible != p[k - 1].Feasible) flips++;
                if (!string.Equals(p[k].Signature, p[k - 1].Signature, StringComparison.Ordinal)) topo++;
                if (!Ok(k) || !Ok(k - 1)) continue;
                validPairs++;
                if (p[k].PressureDropPa == p[k - 1].PressureDropPa) identical++; else changes++;
                double rel = RelStep(p[k].PressureDropPa, p[k - 1].PressureDropPa);
                if (rel > K4JumpThreshold) { isJump[k] = true; steps.Add(100.0 * rel); }
            }
            // Spike = jump AND return: within 2 grid points a jump of > 15 % in the opposite direction brings the value back to
            // within 15 % of the pre-jump level (a step that merely stays within 15 % of the old level is not a return).
            int spikes = 0;
            for (int k = 1; k < n; k++)
            {
                if (!isJump[k]) continue;
                float before = p[k - 1].PressureDropPa, peak = p[k].PressureDropPa;
                for (int m = 1; m <= K4SpikeWindow && k + m < n; m++)
                {
                    if (!Ok(k + m)) continue;
                    float after = p[k + m].PressureDropPa;
                    bool reverse = Math.Sign(after - peak) == -Math.Sign(peak - before) && RelStep(after, peak) > K4JumpThreshold;
                    if (reverse && RelStep(after, before) <= K4JumpThreshold) { isSpike[k] = true; spikes++; break; }
                }
            }
            bool ordinal = validPairs >= 10 && identical >= 0.6 * validPairs;
            int states = 1 + changes;
            double mean = steps.Count > 0 ? steps.Average() : 0.0, max = steps.Count > 0 ? steps.Max() : 0.0;
            bool pass = ordinal
                ? spikes == 0 && steps.Count <= Math.Max(0, states - 1)
                : spikes == 0 && steps.Count <= K4MaxJumps && mean <= 100.0 * K4MaxMeanJump;
            return new K4SweepResult(domain, anchor, axis, n, feas, flips, steps.Count, Math.Round(mean, 2), Math.Round(max, 2), spikes, topo, ordinal, states, pass);
        }

        /// <summary>Runs the 41-point axis sweeps through Base and Mid and evaluates K4 (new definition) per sweep.</summary>
        private static SweepSummary RunK4Sweeps(string domain, IReadOnlyList<(string Name, float Min, float Max)> axes,
            Dictionary<string, float> baseP, Func<Dictionary<string, float>, K4Point> evaluate, string csvPath)
        {
            const int N = K4SweepPoints;
            var midP = new Dictionary<string, float>(baseP, StringComparer.Ordinal);
            foreach (var a in axes) midP[a.Name] = 0.5f * (a.Min + a.Max);
            var anchors = new (string Name, Dictionary<string, float> Params)[] { ("Base", baseP), ("Mid", midP) };
            var jobs = new List<(string Anchor, string Axis, int Step, float Value, Dictionary<string, float> Params)>(anchors.Length * axes.Count * N);
            foreach (var (anchorName, anchorP) in anchors)
                foreach (var a in axes)
                    for (int k = 0; k < N; k++)
                    {
                        float val = a.Min + k / (float)(N - 1) * (a.Max - a.Min);
                        jobs.Add((anchorName, a.Name, k, val, new Dictionary<string, float>(anchorP, StringComparer.Ordinal) { [a.Name] = val }));
                    }

            var results = new K4Point[jobs.Count];
            Parallel.For(0, jobs.Count, i => results[i] = evaluate(jobs[i].Params) with { Step = jobs[i].Step, Value = jobs[i].Value });

            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder("Domain,Anchor,Axis,Step,Value,IsFeasible,WorstGate,PressureDropPa,FlowImbalanceCv,RelStepPct,K4Jump,K4Spike,TopoJump,TopologySignature\n");
            var axisResults = new List<K4SweepResult>();
            for (int s = 0; s < jobs.Count; s += N)
            {
                var pts = results.Skip(s).Take(N).ToArray();
                K4SweepResult r = AnalyzeK4(domain, jobs[s].Anchor, jobs[s].Axis, pts, out bool[] jump, out bool[] spike);
                axisResults.Add(r);
                for (int k = 0; k < N; k++)
                {
                    double rel = k > 0 && pts[k].Feasible && pts[k - 1].Feasible ? 100.0 * RelStep(pts[k].PressureDropPa, pts[k - 1].PressureDropPa) : double.NaN;
                    sb.Append(domain).Append(',').Append(jobs[s].Anchor).Append(',').Append(jobs[s].Axis).Append(',').Append(k).Append(',')
                      .Append(pts[k].Value.ToString("G6", ci)).Append(',').Append(pts[k].Feasible ? 1 : 0).Append(',').Append(pts[k].WorstGate).Append(',')
                      .Append(pts[k].PressureDropPa.ToString("F2", ci)).Append(',').Append(pts[k].Cv.ToString("F4", ci)).Append(',')
                      .Append(rel.ToString("F2", ci)).Append(',').Append(jump[k] ? 1 : 0).Append(',').Append(spike[k] ? 1 : 0).Append(',')
                      .Append(k > 0 && pts[k].Signature != pts[k - 1].Signature ? 1 : 0).Append(",\"").Append(pts[k].Signature).Append("\"\n");
                }
            }
            File.WriteAllText(csvPath, sb.ToString());
            var cont = axisResults.Where(a => !a.Ordinal).ToArray();
            return new SweepSummary(
                Domain: domain,
                TotalSweeps: axisResults.Count,
                K4Pass: axisResults.All(a => a.Pass),
                MaxJumpsPerSweep: cont.Length > 0 ? cont.Max(a => a.Jumps) : 0,
                MaxMeanJumpPct: cont.Length > 0 ? cont.Max(a => a.MeanJumpPct) : 0.0,
                TotalSpikes: axisResults.Sum(a => a.Spikes),
                MaxTopologyJumpsPerSweep: axisResults.Max(a => a.TopologyJumps),
                MeanTopologyJumpsPerSweep: Math.Round(axisResults.Average(a => a.TopologyJumps), 2),
                FeasibleRatePct: Math.Round(100.0 * results.Count(r => r.Feasible) / results.Length, 2),
                OrdinalAxes: axisResults.Where(a => a.Ordinal).Select(a => $"{a.Anchor}:{a.Axis}(states={a.States},jumps={a.Jumps})").ToArray(),
                FailingSweeps: axisResults.Where(a => !a.Pass).Select(a => $"{a.Anchor}:{a.Axis}(jumps={a.Jumps},mean={a.MeanJumpPct}%,spikes={a.Spikes})").ToArray(),
                Axes: axisResults.ToArray());
        }

        private static SweepSummary RunStatorParameterSweeps(ProjectConfig project, StatorCoolingRingTargets targets, string csvPath, string domain = "Stator")
        {
            var axes = project.ParameterBounds.Select(kv => (kv.Key, kv.Value.Min, kv.Value.Max)).ToArray();
            return RunK4Sweeps(domain, axes, new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal), prms =>
            {
                var r = StatorCoolingRingAtlas.EvaluateOne("K4", 0, prms, targets);
                return new K4Point(0, 0f, r.IsFeasible, r.Report.PredictedPressureDropPa, r.Report.PredictedFlowImbalanceCv, r.TopologySignature, r.WorstGate);
            }, csvPath);
        }

        /// <summary>
        /// K4 measurement only (opt-in <c>RUN_VASCULAR_K4=1</c>, <c>VASCULAR_K4_TAG</c>): 41-point sweeps through Base and Mid
        /// for Stator circular (the K4 gate) plus Stator teardrop and Plate1to16 as information.
        /// </summary>
        [Fact]
        public void RunK4SweepMeasurement()
        {
            if (Environment.GetEnvironmentVariable("RUN_VASCULAR_K4") != "1")
            {
                _output.WriteLine("Skipped: set RUN_VASCULAR_K4=1 to run the K4 sweep measurement.");
                return;
            }
            string tag = Environment.GetEnvironmentVariable("VASCULAR_K4_TAG") is { Length: > 0 } t ? t : "dev";
            string outDir = Path.Combine(VascularGalleryAtlas.ResolveResultsDirectory(), $"k4_{tag}");
            Directory.CreateDirectory(outDir);

            var summaries = new List<SweepSummary>();
            ProjectConfig circ = LoadStatorProject(CrossSectionProfile.Circular);
            summaries.Add(RunStatorParameterSweeps(circ, StatorCoolingRingTargets.FromProject(circ), Path.Combine(outDir, "stator_circular_sweeps.csv"), "StatorCircular"));
            ProjectConfig tear = LoadStatorProject(CrossSectionProfile.SmoothTeardrop45);
            summaries.Add(RunStatorParameterSweeps(tear, StatorCoolingRingTargets.FromProject(tear), Path.Combine(outDir, "stator_teardrop_sweeps.csv"), "StatorTeardrop"));
            summaries.Add(RunK4Sweeps("Plate1to16", VascularGalleryAtlas.GenericAxes.Select(a => (a.Name, a.Min, a.Max)).ToArray(),
                VascularGalleryAtlas.GenericAxes.ToDictionary(a => a.Name, a => a.Base, StringComparer.Ordinal), prms =>
                {
                    var spec = VascularGalleryAtlas.CreatePlateSpreader1to16Spec();
                    var net = KV.VascularEngine.Build(spec, VascularGalleryAtlas.ToOptions(prms));
                    string worst = net.Quality.IsFeasible ? "" : net.Quality.Gates.OrderBy(g => g.NormalizedMargin).First().Name;
                    return new K4Point(0, 0f, net.Quality.IsFeasible, net.PredictedPressureDropPa, net.PredictedFlowImbalanceCv, VascularGalleryAtlas.ComputeMetrics(net.Graph).Signature, worst);
                }, Path.Combine(outDir, "plate_sweeps.csv")));

            File.WriteAllText(Path.Combine(outDir, "k4_summary.json"), JsonSerializer.Serialize(summaries, new JsonSerializerOptions { WriteIndented = true }));
            foreach (SweepSummary s in summaries)
            {
                _output.WriteLine($"K4 {s.Domain,-15} pass={s.K4Pass} maxJumps={s.MaxJumpsPerSweep} (<=10) maxMeanJump={s.MaxMeanJumpPct:F1}% (<=20) spikes={s.TotalSpikes} (0) " +
                    $"| topoJumps max={s.MaxTopologyJumpsPerSweep} mean={s.MeanTopologyJumpsPerSweep} | feasible={s.FeasibleRatePct}%");
                _output.WriteLine($"   ordinal: {string.Join(", ", s.OrdinalAxes)}");
                _output.WriteLine($"   failing: {string.Join(", ", s.FailingSweeps)}");
            }
            _output.WriteLine($"Output: {outDir}");
        }

        private static void WriteStatorAtlasCsv(string path, IReadOnlyList<StatorCoolingRingAtlas.AtlasRow> rows, IReadOnlyList<string> paramNames)
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.Append("Set,Index");
            foreach (string n in paramNames) sb.Append(',').Append(n);
            foreach (string g in VascularGateEvaluator.GateNames) sb.Append(",M_").Append(g);
            sb.Append(",IsFeasible,WorstGate,WorstMargin,TotalLengthMm,MeanBifDistMm,SpreadMm,PressureDropPa,FlowImbalanceCv,RuntimeMs\n");

            foreach (var r in rows)
            {
                sb.Append(r.Set).Append(',').Append(r.Index);
                foreach (string n in paramNames) sb.Append(',').Append(r.Parameters[n].ToString("G6", ci));
                foreach (var g in r.Gates) sb.Append(',').Append(g.NormalizedMargin.ToString("G6", ci));
                sb.Append(',').Append(r.IsFeasible ? 1 : 0)
                  .Append(',').Append(r.WorstGate)
                  .Append(',').Append(r.WorstMargin.ToString("G6", ci))
                  .Append(',').Append(r.TotalLengthMm.ToString("F2", ci))
                  .Append(',').Append(r.MeanJunctionDistanceMm.ToString("F2", ci))
                  .Append(',').Append(r.SpreadMm.ToString("F2", ci))
                  .Append(',').Append(r.Report.PredictedPressureDropPa.ToString("F2", ci))
                  .Append(',').Append(r.Report.PredictedFlowImbalanceCv.ToString("F4", ci))
                  .Append(',').Append(r.RuntimeMs.ToString("F2", ci))
                  .Append('\n');
            }
            File.WriteAllText(path, sb.ToString());
        }

        private static void WriteStatorCenterlineCsv(string path, VascularNetwork net)
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.Append("edge,parent,child,k,x,y,z,r\n");
            foreach (VascularTreeEdge e in net.Tree.Edges)
            {
                for (int k = 0; k < e.Points.Count; k++)
                {
                    Vector3 pt = e.Points[k];
                    float r = k < e.Radii.Count ? e.Radii[k] : e.MurrayRadiusMm;
                    sb.Append(e.Id).Append(',')
                      .Append(e.ParentNodeId).Append(',')
                      .Append(e.ChildNodeId).Append(',')
                      .Append(k).Append(',')
                      .Append(pt.X.ToString("F4", ci)).Append(',')
                      .Append(pt.Y.ToString("F4", ci)).Append(',')
                      .Append(pt.Z.ToString("F4", ci)).Append(',')
                      .Append(r.ToString("F4", ci)).Append('\n');
                }
            }
            File.WriteAllText(path, sb.ToString());
        }

        private static object SummarizeStatorSuite(IReadOnlyList<StatorCoolingRingAtlas.AtlasRow> rows)
        {
            int n = rows.Count;
            int feas = rows.Count(r => r.IsFeasible);
            var times = rows.Select(r => r.RuntimeMs).OrderBy(t => t).ToArray();
            var gateFailures = new Dictionary<string, int>(StringComparer.Ordinal);
            foreach (string g in VascularGateEvaluator.GateNames)
            {
                int c = rows.Count(r => r.Gates.Any(x => x.Name == g && !x.Passed));
                if (c > 0) gateFailures[g] = c;
            }
            return new
            {
                Count = n,
                Feasible = feas,
                FeasibleRatePct = 100.0 * feas / Math.Max(1, n),
                ParallelMeanMs = times.Length > 0 ? times.Average() : 0.0,
                ParallelP95Ms = times.Length > 0 ? Percentile(times, 0.95) : 0.0,
                GateFailures = gateFailures
            };
        }

        private static Dictionary<string, double[]> ComputeStatorDeciles(
            IReadOnlyList<StatorCoolingRingAtlas.AtlasRow> rows,
            IReadOnlyList<string> paramNames)
        {
            var result = new Dictionary<string, double[]>(StringComparer.Ordinal);
            if (rows.Count == 0) return result;
            foreach (string p in paramNames)
            {
                var ordered = rows.OrderBy(r => r.Parameters[p]).ToArray();
                var rates = new double[10];
                for (int d = 0; d < 10; d++)
                {
                    int start = d * ordered.Length / 10;
                    int end = (d + 1) * ordered.Length / 10;
                    int cnt = Math.Max(1, end - start);
                    int fails = 0;
                    for (int i = start; i < end; i++)
                        if (!ordered[i].IsFeasible) fails++;
                    rates[d] = 100.0 * fails / cnt;
                }
                result[p] = rates;
            }
            return result;
        }

        // ======================================================================
        // BoxCoolingManifold1to6 Helpers
        // ======================================================================

        private sealed record BoxAtlasRow(
            string Set,
            int Index,
            Dictionary<string, float> Parameters,
            KV.VascularGateResult[] Gates,
            bool IsFeasible,
            string WorstGate,
            float WorstMargin,
            float TotalLengthMm,
            float PressureDropPa,
            float FlowImbalanceCv,
            double RuntimeMs);

        private static BoxAtlasRow[] EvaluateBoxSuite(
            KV.CrossSectionProfile profile,
            (string Name, float Min, float Max, float Base)[] axes,
            int haltonCount,
            string outDir,
            bool exportCenterlines)
        {
            var baseDict = axes.ToDictionary(a => a.Name, a => a.Base, StringComparer.Ordinal);
            var samples = new List<(string Set, int Index, Dictionary<string, float> Params)>(haltonCount + 4);

            // Halton-500 (skip 20)
            for (int k = 0; k < haltonCount; k++)
            {
                var d = new Dictionary<string, float>(baseDict, StringComparer.Ordinal);
                for (int dim = 0; dim < axes.Length; dim++)
                    d[axes[dim].Name] = axes[dim].Min + (float)Halton(k + 21, dim) * (axes[dim].Max - axes[dim].Min);
                samples.Add(("Halton", k, d));
            }

            // 4 Contrast morphologies
            Dictionary<string, float> CloneBox(params (string K, float V)[] ov)
            {
                var d = new Dictionary<string, float>(baseDict, StringComparer.Ordinal);
                foreach (var (k, v) in ov) d[k] = v;
                return d;
            }

            var contrasts = new (string Name, Dictionary<string, float> Params)[]
            {
                ("Base", CloneBox()),
                ("AlphaLow_0.35", CloneBox(("BranchingAlpha", 0.35f))),
                ("AlphaHigh_0.85", CloneBox(("BranchingAlpha", 0.85f))),
                ("BalanceHigh_0.75", CloneBox(("PathBalanceWeight", 0.75f)))
            };
            for (int i = 0; i < contrasts.Length; i++)
                samples.Add((contrasts[i].Name, i, contrasts[i].Params));

            var rows = new BoxAtlasRow[samples.Count];
            Parallel.For(0, samples.Count, i =>
            {
                var (set, index, prms) = samples[i];
                var sw = Stopwatch.StartNew();
                KV.VascularProblemSpec spec = BuildBoxSpec(profile, prms.TryGetValue("CrossSectionAspect", out float asp) ? asp : 1.0f);
                KV.VascularSynthesisOptions opts = BuildBoxOptions(prms);
                KV.VascularNetwork net = KV.VascularEngine.Build(spec, opts);
                sw.Stop();

                KV.VascularGateResult[] gates = net.Quality.Gates.ToArray();
                bool feas = net.Quality.IsFeasible;
                KV.VascularGateResult worst = gates.OrderBy(g => g.NormalizedMargin).First();
                float totalLen = ComputeGraphTotalLength(net.Graph);

                rows[i] = new BoxAtlasRow(
                    set, index, prms, gates, feas,
                    feas ? "" : worst.Name, worst.NormalizedMargin,
                    totalLen, net.PredictedPressureDropPa, net.PredictedFlowImbalanceCv,
                    sw.Elapsed.TotalMilliseconds);
            });

            if (exportCenterlines)
            {
                foreach (var (name, prms) in contrasts)
                {
                    KV.VascularProblemSpec spec = BuildBoxSpec(profile, 1.0f);
                    KV.VascularNetwork net = KV.VascularEngine.Build(spec, BuildBoxOptions(prms));
                    WriteGraphCenterlineCsv(Path.Combine(outDir, $"box_{name}.csv"), net.Graph);
                }
            }

            return rows;
        }

        private static KV.VascularProblemSpec BuildBoxSpec(KV.CrossSectionProfile profile, float aspect)
        {
            KV.VascularProblemSpec baseSpec = VascularKernelTests.CreateBoxCoolingManifold1to6Spec(profile);
            return baseSpec with
            {
                CrossSection = KV.CrossSectionSpec.Create(profile, Vector3.UnitZ, aspect)
            };
        }

        private static KV.VascularSynthesisOptions BuildBoxOptions(Dictionary<string, float> p) => new(
            BranchingAlpha: p["BranchingAlpha"],
            TargetBranchAngleDeg: p["TargetBranchAngleDeg"],
            MinBendRadiusRatio: p["MinBendRadiusRatio"],
            PathBalanceWeight: p["PathBalanceWeight"],
            MurrayExponent: p["MurrayExponent"],
            BaseChannelScale: p["BaseChannelScale"],
            ObstacleOverpassBias: p["ObstacleOverpassBias"],
            HydraulicBalanceGain: p["HydraulicBalanceGain"],
            ResidualThroatTilt: p["ResidualThroatTilt"]);

        private static float ComputeGraphTotalLength(KV.VascularTopologyGraph graph)
        {
            float sum = 0f;
            foreach (KV.VascularGraphEdge e in graph.Edges)
                for (int k = 1; k < e.Points.Count; k++)
                    sum += Vector3.Distance(e.Points[k], e.Points[k - 1]);
            return sum;
        }

        private static void WriteBoxAtlasCsv(string path, IReadOnlyList<BoxAtlasRow> rows, IReadOnlyList<string> paramNames)
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.Append("Set,Index");
            foreach (string n in paramNames) sb.Append(',').Append(n);
            foreach (string g in KV.VascularQualityEvaluator.HardGateNames) sb.Append(",M_").Append(g);
            sb.Append(",IsFeasible,WorstGate,WorstMargin,TotalLengthMm,PressureDropPa,FlowImbalanceCv,RuntimeMs\n");

            foreach (var r in rows)
            {
                sb.Append(r.Set).Append(',').Append(r.Index);
                foreach (string n in paramNames) sb.Append(',').Append(r.Parameters[n].ToString("G6", ci));
                foreach (var g in r.Gates) sb.Append(',').Append(g.NormalizedMargin.ToString("G6", ci));
                sb.Append(',').Append(r.IsFeasible ? 1 : 0)
                  .Append(',').Append(r.WorstGate)
                  .Append(',').Append(r.WorstMargin.ToString("G6", ci))
                  .Append(',').Append(r.TotalLengthMm.ToString("F2", ci))
                  .Append(',').Append(r.PressureDropPa.ToString("F2", ci))
                  .Append(',').Append(r.FlowImbalanceCv.ToString("F4", ci))
                  .Append(',').Append(r.RuntimeMs.ToString("F2", ci))
                  .Append('\n');
            }
            File.WriteAllText(path, sb.ToString());
        }

        private static void WriteGraphCenterlineCsv(string path, KV.VascularTopologyGraph graph)
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.Append("edge,parent,child,k,x,y,z,r\n");
            foreach (KV.VascularGraphEdge e in graph.Edges)
            {
                for (int k = 0; k < e.Points.Count; k++)
                {
                    Vector3 pt = e.Points[k];
                    float r = k < e.RadiiMm.Count ? e.RadiiMm[k] : e.EndRadiusMm;
                    sb.Append(e.Id).Append(',')
                      .Append(e.StartNodeId).Append(',')
                      .Append(e.EndNodeId).Append(',')
                      .Append(k).Append(',')
                      .Append(pt.X.ToString("F4", ci)).Append(',')
                      .Append(pt.Y.ToString("F4", ci)).Append(',')
                      .Append(pt.Z.ToString("F4", ci)).Append(',')
                      .Append(r.ToString("F4", ci)).Append('\n');
                }
            }
            File.WriteAllText(path, sb.ToString());
        }

        private static object SummarizeBoxSuite(IReadOnlyList<BoxAtlasRow> rows)
        {
            int n = rows.Count;
            int feas = rows.Count(r => r.IsFeasible);
            var times = rows.Select(r => r.RuntimeMs).OrderBy(t => t).ToArray();
            var gateFailures = new Dictionary<string, int>(StringComparer.Ordinal);
            foreach (string g in KV.VascularQualityEvaluator.HardGateNames)
            {
                int c = rows.Count(r => r.Gates.Any(x => x.Name == g && !x.Passed));
                if (c > 0) gateFailures[g] = c;
            }
            return new
            {
                Count = n,
                Feasible = feas,
                FeasibleRatePct = 100.0 * feas / Math.Max(1, n),
                ParallelMeanMs = times.Length > 0 ? times.Average() : 0.0,
                ParallelP95Ms = times.Length > 0 ? Percentile(times, 0.95) : 0.0,
                GateFailures = gateFailures
            };
        }

        // ======================================================================
        // Voxel Cross-Section Proof Export (K5)
        // ======================================================================

        private sealed record CrossSectionProofSummary(
            string Profile,
            string Probe,
            float RMaskMm,
            float FluidRadiusMm,
            float RmsMm,
            float RmsVoxelRatio,
            int MatchedRays);

        private readonly record struct SliceProbe(string Name, Vector3 Center, Vector3 Tangent, float FluidRadiusMm, float EndCircularFade);

        private static List<CrossSectionProofSummary> ExportCrossSectionProofCsv(string csvPath)
        {
            const float voxelSizeMm = 0.35f;
            var summaries = new List<CrossSectionProofSummary>();
            var sb = new StringBuilder();
            var ci = CultureInfo.InvariantCulture;
            sb.Append("profile,probe,r_mask_mm,fluid_radius_mm,fade,rms_mm,voxel_size_mm,phi_rad,r_voxel_mm,r_analytic_mm,u_voxel_mm,v_voxel_mm,u_analytic_mm,v_analytic_mm\n");

            var profiles = new[]
            {
                KV.CrossSectionSpec.Circular(Vector3.UnitZ),
                KV.CrossSectionSpec.Create(KV.CrossSectionProfile.SmoothTeardrop45, Vector3.UnitZ, 1.0f)
            };

            RunPicoGk(voxelSizeMm, () =>
            {
                foreach (KV.CrossSectionSpec section in profiles)
                {
                    (KV.VascularTopologyGraph graph, KV.VascularProblemSpec problem, SliceProbe[] probes, float rMask) =
                        BuildSynthetic3DYJunction(section);

                    using Voxels fluid = VascularVoxelBuilder.BuildFluidVoxels(graph, problem);
                    using Mesh mesh = new(fluid);
                    List<StlTriangle> tris = PicoGkMeshMetrics.ToTriangles(mesh)
                        .Where(t => t.A != t.B && t.B != t.C && t.C != t.A)
                        .ToList();

                    foreach (SliceProbe probe in probes)
                    {
                        var rayData = SliceCrossSectionRays(tris, probe, section, out float rmsMm, out int matchedRays);
                        summaries.Add(new CrossSectionProofSummary(
                            section.Profile.ToString(),
                            probe.Name,
                            rMask,
                            probe.FluidRadiusMm,
                            rmsMm,
                            rmsMm / voxelSizeMm,
                            matchedRays));

                        foreach (var ray in rayData)
                        {
                            sb.Append(section.Profile).Append(',')
                              .Append(probe.Name).Append(',')
                              .Append(rMask.ToString("F3", ci)).Append(',')
                              .Append(probe.FluidRadiusMm.ToString("F3", ci)).Append(',')
                              .Append(probe.EndCircularFade.ToString("F3", ci)).Append(',')
                              .Append(rmsMm.ToString("F5", ci)).Append(',')
                              .Append(voxelSizeMm.ToString("F3", ci)).Append(',')
                              .Append(ray.Phi.ToString("F5", ci)).Append(',')
                              .Append(ray.RVoxel.ToString("F5", ci)).Append(',')
                              .Append(ray.RAnalytic.ToString("F5", ci)).Append(',')
                              .Append(ray.UVoxel.ToString("F5", ci)).Append(',')
                              .Append(ray.VVoxel.ToString("F5", ci)).Append(',')
                              .Append(ray.UAnalytic.ToString("F5", ci)).Append(',')
                              .Append(ray.VAnalytic.ToString("F5", ci)).Append('\n');
                        }
                    }
                }
            });

            File.WriteAllText(csvPath, sb.ToString());
            return summaries;
        }

        private static (KV.VascularTopologyGraph Graph, KV.VascularProblemSpec Problem, SliceProbe[] Probes, float RMask)
            BuildSynthetic3DYJunction(KV.CrossSectionSpec section)
        {
            const float rTrunk = 5.0f;
            const float rBranch = 3.8f;
            const float trunkLen = 26.0f;
            const float halfAngleRad = 20.0f * MathF.PI / 180.0f;

            Vector3 pInlet = Vector3.Zero;
            Vector3 pJunc = new(trunkLen, 0f, 0f);

            const int trunkSamples = 53;
            var trunkPts = new List<Vector3>(trunkSamples);
            var trunkRadii = new List<float>(trunkSamples);
            var trunkFades = new List<float>(trunkSamples);
            for (int i = 0; i < trunkSamples; i++)
            {
                float u = i / (float)(trunkSamples - 1);
                trunkPts.Add(Vector3.Lerp(pInlet, pJunc, u));
                trunkRadii.Add(rTrunk);
                trunkFades.Add(KV.CrossSectionSpec.SmoothStep(u / 0.15f));
            }

            Vector3 dirA0 = Vector3.Normalize(new Vector3(MathF.Cos(halfAngleRad), MathF.Sin(halfAngleRad), 0f));
            Vector3 pOutA = pJunc + new Vector3(34f, 18f, 14f);
            Vector3 dirA1 = Vector3.Normalize(new Vector3(0.85f, 0.35f, 0.39f));
            SampleCubicHermite(pJunc, pOutA, dirA0 * 36f, dirA1 * 36f, 65, rBranch, out List<Vector3> ptsA, out List<float> radiiA, out List<float> fadesA);

            Vector3 dirB0 = Vector3.Normalize(new Vector3(MathF.Cos(halfAngleRad), -MathF.Sin(halfAngleRad), 0f));
            Vector3 pOutB = pJunc + new Vector3(34f, -18f, -6f);
            Vector3 dirB1 = Vector3.Normalize(new Vector3(0.88f, -0.44f, -0.17f));
            SampleCubicHermite(pJunc, pOutB, dirB0 * 36f, dirB1 * 36f, 65, rBranch, out List<Vector3> ptsB, out List<float> radiiB, out List<float> fadesB);

            var nodes = new KV.VascularGraphNode[]
            {
                new(0, KV.VascularNodeKind.Inlet, pInlet, Vector3.UnitX, 0, 1.0f, new[] { 0 }),
                new(1, KV.VascularNodeKind.Junction, pJunc, Vector3.UnitX, -1, 1.0f, new[] { 0, 1, 2 }),
                new(2, KV.VascularNodeKind.Outlet, pOutA, dirA1, 0, 0.5f, new[] { 1 }),
                new(3, KV.VascularNodeKind.Outlet, pOutB, dirB1, 1, 0.5f, new[] { 2 })
            };

            var edges = new KV.VascularGraphEdge[]
            {
                new(0, 0, 1, 1.0f, rTrunk, rTrunk, trunkLen, trunkPts, trunkRadii, trunkFades),
                new(1, 1, 2, 0.5f, rBranch, rBranch, 40f, ptsA, radiiA, fadesA),
                new(2, 1, 3, 0.5f, rBranch, rBranch, 40f, ptsB, radiiB, fadesB)
            };

            var graph = new KV.VascularTopologyGraph(nodes, edges, IsTree: true);
            var problem = new KV.VascularProblemSpec(
                Name: "Synthetic3DYJunction",
                Inlets: new[] { new KV.VascularPort("inlet", pInlet, Vector3.UnitX, rTrunk, 1.0f) },
                Outlets: new[]
                {
                    new KV.VascularPort("outlet_a", pOutA, -dirA1, rBranch, 0.5f),
                    new KV.VascularPort("outlet_b", pOutB, -dirB1, rBranch, 0.5f)
                },
                KeepIn: new KV.AxisAlignedBoxKeepIn(new Vector3(-20f, -40f, -30f), new Vector3(80f, 40f, 30f)),
                Obstacles: Array.Empty<KV.VascularObstacleSpec>(),
                CostModifiers: Array.Empty<KV.ISdfCostModifier>(),
                CrossSection: section,
                WallThicknessEvaluator: r => MathF.Max(1.6f, 0.35f * r),
                Limits: KV.VascularHardLimits.Default,
                RoutingUpAxis: Vector3.UnitZ);

            float rFilletFluid = Math.Clamp(0.35f * rBranch, 0.8f, 2.2f);
            float rMaskFluid = 2.0f * rTrunk + 0.5f * rFilletFluid;

            int straightIdx = 24;
            int curvedIdx = ptsA.Count / 2;
            Vector3 curvedTan = Vector3.Normalize(ptsA[curvedIdx + 1] - ptsA[curvedIdx - 1]);
            float nearMaskX = MathF.Max(8.0f, trunkLen - (rMaskFluid + 0.8f));
            int nearMaskIdx = Math.Clamp((int)MathF.Round((nearMaskX / trunkLen) * (trunkSamples - 1)), 1, trunkSamples - 2);

            var probes = new[]
            {
                new SliceProbe("StraightTrunk", trunkPts[straightIdx], Vector3.UnitX, rTrunk, trunkFades[straightIdx]),
                new SliceProbe("CurvedRisingBranchA", ptsA[curvedIdx], curvedTan, radiiA[curvedIdx], fadesA[curvedIdx]),
                new SliceProbe("NearJunctionRMask", trunkPts[nearMaskIdx], Vector3.UnitX, rTrunk, trunkFades[nearMaskIdx])
            };
            return (graph, problem, probes, rMaskFluid);
        }

        private static void SampleCubicHermite(
            Vector3 p0, Vector3 p1, Vector3 m0, Vector3 m1, int samples, float radiusMm,
            out List<Vector3> pts, out List<float> radii, out List<float> fades)
        {
            pts = new List<Vector3>(samples);
            radii = new List<float>(samples);
            fades = new List<float>(samples);
            for (int i = 0; i < samples; i++)
            {
                float t = i / (float)(samples - 1), t2 = t * t, t3 = t2 * t;
                pts.Add((2f * t3 - 3f * t2 + 1f) * p0 + (t3 - 2f * t2 + t) * m0 + (-2f * t3 + 3f * t2) * p1 + (t3 - t2) * m1);
                radii.Add(radiusMm);
                fades.Add(1.0f - KV.CrossSectionSpec.SmoothStep((t - 0.85f) / 0.15f));
            }
        }

        private readonly record struct RaySample(float Phi, float RVoxel, float RAnalytic, float UVoxel, float VVoxel, float UAnalytic, float VAnalytic);

        private static List<RaySample> SliceCrossSectionRays(
            IReadOnlyList<StlTriangle> triangles,
            SliceProbe probe,
            KV.CrossSectionSpec section,
            out float rmsMm,
            out int matchedRays)
        {
            Vector3 tUnit = Vector3.Normalize(probe.Tangent);
            Vector3 refUp = MathF.Abs(Vector3.Dot(tUnit, Vector3.UnitZ)) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
            Vector3 eUp = Vector3.Normalize(refUp - Vector3.Dot(refUp, tUnit) * tUnit);
            Vector3 eSide = Vector3.Normalize(Vector3.Cross(eUp, tUnit));

            float maxCapture = 2.2f * probe.FluidRadiusMm * section.MaxRadiusFactor;
            float maxCaptureSq = maxCapture * maxCapture;

            var segments = new List<(Vector2 A, Vector2 B)>();
            Span<Vector3> hits = stackalloc Vector3[3];

            foreach (StlTriangle tri in triangles)
            {
                float dA = Vector3.Dot(tri.A - probe.Center, tUnit);
                float dB = Vector3.Dot(tri.B - probe.Center, tUnit);
                float dC = Vector3.Dot(tri.C - probe.Center, tUnit);
                if ((dA > 0f && dB > 0f && dC > 0f) || (dA < 0f && dB < 0f && dC < 0f)) continue;

                int hitCount = 0;
                TryAddPlaneCrossing(tri.A, tri.B, dA, dB, hits, ref hitCount);
                TryAddPlaneCrossing(tri.B, tri.C, dB, dC, hits, ref hitCount);
                TryAddPlaneCrossing(tri.C, tri.A, dC, dA, hits, ref hitCount);
                if (hitCount < 2) continue;

                Vector3 p0 = hits[0] - probe.Center;
                Vector3 p1 = hits[1] - probe.Center;
                if (p0.LengthSquared() > maxCaptureSq && p1.LengthSquared() > maxCaptureSq) continue;

                Vector2 a2 = new(Vector3.Dot(p0, eSide), Vector3.Dot(p0, eUp));
                Vector2 b2 = new(Vector3.Dot(p1, eSide), Vector3.Dot(p1, eUp));
                if (Vector2.DistanceSquared(a2, b2) > 1e-10f)
                    segments.Add((a2, b2));
            }

            const int RayCount = 72;
            var samples = new List<RaySample>(RayCount);
            double sumSq = 0.0;
            matchedRays = 0;

            for (int k = 0; k < RayCount; k++)
            {
                float phi = k * (2.0f * MathF.PI / RayCount);
                float cos = MathF.Cos(phi);
                float sin = MathF.Sin(phi);
                Vector2 rayDir = new(cos, sin);

                float bestDist = float.PositiveInfinity;
                foreach ((Vector2 a, Vector2 b) in segments)
                {
                    if (TryIntersectRaySegment(rayDir, a, b, out float dist) &&
                        dist > 0.1f * probe.FluidRadiusMm &&
                        dist < bestDist)
                    {
                        bestDist = dist;
                    }
                }

                Vector3 dirWorld = cos * eSide + sin * eUp;
                float rAnalytic = section.Radius(probe.FluidRadiusMm, dirWorld, tUnit, probe.EndCircularFade);
                if (float.IsFinite(bestDist))
                {
                    double err = bestDist - rAnalytic;
                    sumSq += err * err;
                    matchedRays++;
                    samples.Add(new RaySample(phi, bestDist, rAnalytic, bestDist * cos, bestDist * sin, rAnalytic * cos, rAnalytic * sin));
                }
            }

            rmsMm = matchedRays > 0 ? (float)Math.Sqrt(sumSq / matchedRays) : float.PositiveInfinity;
            return samples;
        }

        private static void TryAddPlaneCrossing(Vector3 p0, Vector3 p1, float d0, float d1, Span<Vector3> hits, ref int hitCount)
        {
            if (hitCount >= 2 || (MathF.Abs(d0) < 1e-6f && MathF.Abs(d1) < 1e-6f)) return;
            if ((d0 >= 0f && d1 < 0f) || (d0 < 0f && d1 >= 0f) || (d0 > 0f && d1 <= 0f) || (d0 <= 0f && d1 > 0f))
            {
                float denom = d0 - d1;
                if (MathF.Abs(denom) < 1e-8f) return;
                float t = Math.Clamp(d0 / denom, 0f, 1f);
                Vector3 hit = p0 + t * (p1 - p0);
                if (hitCount == 1 && Vector3.DistanceSquared(hits[0], hit) < 1e-10f) return;
                hits[hitCount++] = hit;
            }
        }

        private static bool TryIntersectRaySegment(Vector2 rayDir, Vector2 a, Vector2 b, out float tRay)
        {
            Vector2 s = b - a;
            float denom = rayDir.X * s.Y - rayDir.Y * s.X;
            if (MathF.Abs(denom) < 1e-8f) { tRay = 0f; return false; }
            float t = (a.X * s.Y - a.Y * s.X) / denom;
            float u = (a.X * rayDir.Y - a.Y * rayDir.X) / denom;
            if (t > 0f && u >= -1e-4f && u <= 1.0001f) { tRay = t; return true; }
            tRay = 0f;
            return false;
        }

        private static void RunPicoGk(float voxelSizeMm, Action body)
        {
            Exception? captured = null;
            var kernel = new PicoGkKernel();
            kernel.RunHosted(voxelSizeMm, () =>
            {
                try { body(); }
                catch (Exception ex) { captured = ex; }
            });
            if (captured != null)
                ExceptionDispatchInfo.Capture(captured).Throw();
        }

        // ======================================================================
        // Utility Helpers
        // ======================================================================

        private static double Halton(int index, int dim)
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

        private static double Percentile(double[] values, double q)
        {
            double[] sorted = values.OrderBy(v => v).ToArray();
            return sorted[Math.Min(sorted.Length - 1, (int)Math.Floor(q * (sorted.Length - 1)))];
        }

        private static double StdDev(IEnumerable<double> values)
        {
            double[] a = values.ToArray();
            if (a.Length < 2) return 0.0;
            double m = a.Average();
            return Math.Sqrt(a.Sum(x => (x - m) * (x - m)) / (a.Length - 1));
        }

        private static string ResolvePreviewOutputDirectory()
        {
            string? dir = AppContext.BaseDirectory;
            while (dir != null && !File.Exists(Path.Combine(dir, "FluidForge.sln")))
                dir = Path.GetDirectoryName(dir);
            return Path.Combine(dir ?? Directory.GetCurrentDirectory(), "results", "Vascular_v5_preview");
        }

        private void LogGateBreakdown(string label, IReadOnlyList<StatorCoolingRingAtlas.AtlasRow> rows)
        {
            var fails = new List<string>();
            foreach (string g in VascularGateEvaluator.GateNames)
            {
                int c = rows.Count(r => r.Gates.Any(x => x.Name == g && !x.Passed));
                if (c > 0) fails.Add($"{g}={c} ({100.0 * c / rows.Count:F2}%)");
            }
            _output.WriteLine($"  Gates [{label}]: {(fails.Count == 0 ? "ALL 0 FAILURES" : string.Join(", ", fails))}");
        }

        private void LogBoxGateBreakdown(string label, IReadOnlyList<BoxAtlasRow> rows)
        {
            var fails = new List<string>();
            foreach (string g in KV.VascularQualityEvaluator.HardGateNames)
            {
                int c = rows.Count(r => r.Gates.Any(x => x.Name == g && !x.Passed));
                if (c > 0) fails.Add($"{g}={c} ({100.0 * c / rows.Count:F2}%)");
            }
            _output.WriteLine($"  Gates [{label}]: {(fails.Count == 0 ? "ALL 0 FAILURES" : string.Join(", ", fails))}");
        }
    }
}
