using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Threading.Tasks;
using FluidForge.Core;
using FluidForge.Projects.StatorCoolingRing;
using Xunit;
using Xunit.Abstractions;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Tests
{
    /// <summary>
    /// Plan 9.9 task 3: efficiency of <c>UpperLowerSplitBias</c> for the real BoTorch worker without CFD.
    /// The unchanged worker (<c>scripts/optimizers/botorch_worker.py</c>: Sobol cold start 2d, SingleTaskGP per objective and
    /// constraint, qLogNEHVI on the unit cube, all parameters continuous) optimises the Stator kernel objective
    /// (PredictedPressureDropPa, PredictedFlowImbalanceCv, both minimised; geometry feasibility as constraint, infeasible
    /// designs reported as InfeasiblePreSolve without objectives exactly like the CFD pipeline) with the same budget for
    /// two arms: <c>free</c> (10 D) and <c>frozen</c> (UpperLowerSplitBias fixed at its Base value, 9 D).
    /// Hypervolume uses a reference point fixed beforehand from the Halton-2000 atlas (95 % quantiles: 3500 Pa, Cv 0.80)
    /// and is normalised by the hypervolume of the atlas Pareto front.
    /// Opt-in: <c>RUN_VASCULAR_BOTORCH=1</c>, <c>VASCULAR_BOTORCH_PYTHON</c>, <c>VASCULAR_BOTORCH_BUDGET</c> (80),
    /// <c>VASCULAR_BOTORCH_SEEDS</c> ("1,2,3"), <c>VASCULAR_BOTORCH_TAG</c>.
    /// </summary>
    [Trait("Category", "AtlasV5")]
    [Collection(ProcessWideStateCollection.Name)]
    public sealed class VascularBoTorchSplitBiasStudy
    {
        private const string SplitParam = "UpperLowerSplitBias";
        private const double RefDp = 3500.0, RefCv = 0.80;
        private readonly ITestOutputHelper _output;
        public VascularBoTorchSplitBiasStudy(ITestOutputHelper output) => _output = output;

        private sealed record Eval(int N, Dictionary<string, double> Params, bool Feasible, double Dp, double Cv, double Violation, double Hv, string Strategy, double WorkerSec);

        [Fact]
        public void RunSplitBiasEfficiencyStudy()
        {
            if (Environment.GetEnvironmentVariable("RUN_VASCULAR_BOTORCH") != "1")
            {
                _output.WriteLine("Skipped: set RUN_VASCULAR_BOTORCH=1 (and VASCULAR_BOTORCH_PYTHON) to run the BoTorch split-bias study.");
                return;
            }
            string python = Environment.GetEnvironmentVariable("VASCULAR_BOTORCH_PYTHON") ?? "python3";
            int budget = int.TryParse(Environment.GetEnvironmentVariable("VASCULAR_BOTORCH_BUDGET"), out int b) ? b : 80;
            int[] seeds = (Environment.GetEnvironmentVariable("VASCULAR_BOTORCH_SEEDS") ?? "1,2,3").Split(',').Select(s => int.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            string tag = Environment.GetEnvironmentVariable("VASCULAR_BOTORCH_TAG") is { Length: > 0 } t ? t : "dev";
            string root = Path.GetDirectoryName(VascularGalleryAtlas.ResolveResultsDirectory())!;
            string repo = Path.GetDirectoryName(root)!;
            string worker = Path.Combine(repo, "scripts", "optimizers", "botorch_worker.py");
            string outDir = Path.Combine(VascularGalleryAtlas.ResolveResultsDirectory(), $"botorch_splitbias_{tag}");
            Directory.CreateDirectory(outDir);

            ProjectConfig project = VascularGalleryAtlas.LoadStatorProject(KV.CrossSectionProfile.Circular);
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);

            // Normalisation: hypervolume of the dense Halton-2000 front (same evaluator, same reference point)
            var atlasDomain = VascularGalleryAtlas.BuildStatorDomain(KV.CrossSectionProfile.Circular);
            var atlasSamples = VascularGalleryAtlas.BuildSamples(atlasDomain.Axes, 2000).Where(s => s.Set == "Halton").ToList();
            var atlasPts = new (bool F, double Dp, double Cv)[atlasSamples.Count];
            Parallel.For(0, atlasSamples.Count, i =>
            {
                var r = StatorCoolingRingAtlas.EvaluateOne("Atlas", i, atlasSamples[i].Params, targets);
                atlasPts[i] = (r.IsFeasible, r.Report.PredictedPressureDropPa, r.Report.PredictedFlowImbalanceCv);
            });
            double hvAtlas = Hypervolume(atlasPts.Where(p => p.F).Select(p => (p.Dp, p.Cv)));

            var runs = new List<(string Arm, int Seed)>();
            foreach (int s in seeds) { runs.Add(("free", s)); runs.Add(("frozen", s)); }
            var results = new Dictionary<string, List<Eval>>();
            object gate = new();
            Parallel.ForEach(runs, new ParallelOptions { MaxDegreeOfParallelism = 6 }, run =>
            {
                var evals = RunOne(run.Arm, run.Seed, budget, project, targets, python, worker, Path.Combine(outDir, $"{run.Arm}_s{run.Seed}"));
                lock (gate) results[$"{run.Arm}_s{run.Seed}"] = evals;
            });

            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder("Arm,Seed,N,Feasible,PressureDropPa,FlowImbalanceCv,Violation,HvNorm,Strategy,WorkerSec," + string.Join(',', project.ParameterBounds.Keys) + "\n");
            var summary = new Dictionary<string, object> { ["RefPoint"] = new { Dp = RefDp, Cv = RefCv }, ["HvAtlasHalton2000"] = hvAtlas, ["Budget"] = budget };
            foreach (var (key, evals) in results.OrderBy(k => k.Key))
            {
                string arm = key.Split('_')[0]; int seed = int.Parse(key.Split("_s")[1], ci);
                foreach (Eval e in evals)
                    sb.Append(arm).Append(',').Append(seed).Append(',').Append(e.N).Append(',').Append(e.Feasible ? 1 : 0).Append(',')
                      .Append(e.Dp.ToString("F2", ci)).Append(',').Append(e.Cv.ToString("F4", ci)).Append(',').Append(e.Violation.ToString("F4", ci)).Append(',')
                      .Append((e.Hv / hvAtlas).ToString("F5", ci)).Append(',').Append(e.Strategy).Append(',').Append(e.WorkerSec.ToString("F2", ci)).Append(',')
                      .Append(string.Join(',', project.ParameterBounds.Keys.Select(k => e.Params.TryGetValue(k, out double v) ? v.ToString("G6", ci) : ""))).Append('\n');
            }
            File.WriteAllText(Path.Combine(outDir, "history.csv"), sb.ToString());
            foreach (string arm in new[] { "free", "frozen" })
            {
                var arms = results.Where(k => k.Key.StartsWith(arm + "_", StringComparison.Ordinal)).Select(k => k.Value).ToList();
                double At(List<Eval> ev, int n) => ev.Where(e => e.N <= n).Select(e => e.Hv).DefaultIfEmpty(0).Max() / hvAtlas;
                summary[arm] = new
                {
                    Runs = arms.Count,
                    HvNormAt40 = arms.Select(ev => Math.Round(At(ev, 40), 4)).ToArray(),
                    HvNormAt60 = arms.Select(ev => Math.Round(At(ev, 60), 4)).ToArray(),
                    HvNormFinal = arms.Select(ev => Math.Round(At(ev, budget), 4)).ToArray(),
                    MeanHvNormFinal = Math.Round(arms.Average(ev => At(ev, budget)), 4),
                    FeasibleFraction = arms.Select(ev => Math.Round(ev.Count(e => e.Feasible) / (double)ev.Count, 3)).ToArray(),
                    BestDp = arms.Select(ev => Math.Round(ev.Where(e => e.Feasible).Select(e => e.Dp).DefaultIfEmpty(double.NaN).Min(), 1)).ToArray(),
                    BestCv = arms.Select(ev => Math.Round(ev.Where(e => e.Feasible).Select(e => e.Cv).DefaultIfEmpty(double.NaN).Min(), 4)).ToArray()
                };
            }
            File.WriteAllText(Path.Combine(outDir, "summary.json"), JsonSerializer.Serialize(summary, new JsonSerializerOptions { WriteIndented = true }));
            _output.WriteLine(JsonSerializer.Serialize(summary));
            Assert.All(results.Values, ev => Assert.Equal(budget, ev.Count));
        }

        private List<Eval> RunOne(string arm, int seed, int budget, ProjectConfig project, StatorCoolingRingTargets targets, string python, string worker, string dir)
        {
            Directory.CreateDirectory(dir);
            var free = project.ParameterBounds.Where(kv => arm == "free" || kv.Key != SplitParam).ToList();
            var request = new ExternalOptimizerRequest
            {
                Algorithm = "BoTorch", Acquisition = "Auto", BatchSize = 1, Seed = seed,
                Parameters = free.Select(kv => new ExternalParameterSpec
                {
                    Name = kv.Key, Min = kv.Value.Min, Max = kv.Value.Max,
                    BaseValue = project.BaseParameters.TryGetValue(kv.Key, out float bv) ? bv : 0.5 * (kv.Value.Min + kv.Value.Max)
                }).ToList(),
                Objectives = new List<ExternalObjectiveSpec>
                {
                    new() { Name = "PressureDropPa", Direction = "Minimize", ReferencePoint = RefDp },
                    new() { Name = "FlowImbalanceCv", Direction = "Minimize", ReferencePoint = RefCv }
                },
                Constraints = new List<ExternalConstraintSpec> { new() { Name = "GeometryViolation", IsPreSolve = true } }
            };
            var evals = new List<Eval>(budget);
            for (int n = 1; n <= budget; n++)
            {
                request.Iteration = n;
                string reqPath = Path.Combine(dir, "request.json"), respPath = Path.Combine(dir, "response.json");
                File.WriteAllText(reqPath, ExternalOptimizerProtocol.SerializeRequest(request));
                var sw = Stopwatch.StartNew();
                var psi = new ProcessStartInfo(python, $"\"{worker}\" --request \"{reqPath}\" --response \"{respPath}\"")
                { UseShellExecute = false, RedirectStandardOutput = true, RedirectStandardError = true };
                psi.Environment["OMP_NUM_THREADS"] = "3";
                psi.Environment["MKL_NUM_THREADS"] = "3";
                using (var proc = Process.Start(psi)!)
                {
                    string err = proc.StandardError.ReadToEnd();
                    proc.StandardOutput.ReadToEnd();
                    proc.WaitForExit();
                    if (proc.ExitCode != 0) throw new InvalidOperationException($"worker failed ({arm} s{seed} n{n}): {err}");
                }
                sw.Stop();
                var resp = ExternalOptimizerProtocol.DeserializeResponse(File.ReadAllText(respPath))!;
                if (resp.Error != null || resp.Candidates.Count == 0) throw new InvalidOperationException($"worker error: {resp.Error}");
                var cand = resp.Candidates[0].Parameters;
                var prms = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal);
                foreach (var (k, v) in cand) prms[k] = (float)v;
                var row = StatorCoolingRingAtlas.EvaluateOne($"{arm}{seed}", n, prms, targets);
                double violation = -row.WorstMargin;   // <= 0 feasible
                var obs = new ExternalObservation
                {
                    Iteration = n, Variant = 0, Status = row.IsFeasible ? "Feasible" : "InfeasiblePreSolve",
                    Parameters = new Dictionary<string, double>(cand, StringComparer.Ordinal),
                    ConstraintViolations = new Dictionary<string, double> { ["GeometryViolation"] = row.IsFeasible ? Math.Min(0.0, violation) : Math.Max(1e-3, violation) }
                };
                if (row.IsFeasible)
                {
                    obs.Objectives["PressureDropPa"] = row.Report.PredictedPressureDropPa;
                    obs.Objectives["FlowImbalanceCv"] = row.Report.PredictedFlowImbalanceCv;
                }
                request.History.Add(obs);
                double hv = Hypervolume(request.History.Where(o => o.Status == "Feasible").Select(o => (o.Objectives["PressureDropPa"], o.Objectives["FlowImbalanceCv"])));
                evals.Add(new Eval(n, prms.ToDictionary(k => k.Key, k => (double)k.Value), row.IsFeasible, row.Report.PredictedPressureDropPa,
                    row.Report.PredictedFlowImbalanceCv, violation, hv, resp.Diagnostics.GetValueOrDefault("strategy", ""), sw.Elapsed.TotalSeconds));
            }
            return evals;
        }

        /// <summary>2D hypervolume (both minimised) dominated w.r.t. (RefDp, RefCv).</summary>
        internal static double Hypervolume(IEnumerable<(double Dp, double Cv)> pts)
        {
            var p = pts.Where(x => x.Dp < RefDp && x.Cv < RefCv).OrderBy(x => x.Dp).ThenBy(x => x.Cv).ToList();
            double hv = 0, bestCv = RefCv;
            foreach (var (dp, cv) in p)
            {
                if (cv >= bestCv) continue;
                hv += (RefDp - dp) * (bestCv - cv);
                bestCv = cv;
            }
            return hv;
        }
    }
}
