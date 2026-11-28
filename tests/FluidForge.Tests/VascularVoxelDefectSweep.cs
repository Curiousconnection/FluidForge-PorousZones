using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using PicoGK;
using Xunit;
using Xunit.Abstractions;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Tests
{
    /// <summary>
    /// Merge gate G2 measurement (plan 9.5): pushes designs that PASS the pure-C# hard gates through the production voxel
    /// pipeline (<see cref="VascularVoxelBuilder"/>) and counts "shipped defects", i.e. designs the evaluator accepts but
    /// whose solid is broken: non-watertight or multi-component fluid / shell, fluid leaking out of the shell, shell walls
    /// intruding into obstacle clearance or the keep-in boundary (outside port regions).
    /// Opt-in: <c>RUN_VASCULAR_VOXEL_SWEEP=1</c>. Env: <c>VASCULAR_SWEEP_N</c> feasible designs per domain (default 30),
    /// <c>VASCULAR_SWEEP_VOXEL</c> voxel size in mm (default 0.5), <c>VASCULAR_SWEEP_TAG</c> output folder suffix.
    /// Needs PicoGK (run under <c>xvfb-run</c> with <c>libpicogk.so</c> next to the test DLL).
    /// </summary>
    [Trait("Category", "AtlasV5")]
    [Collection(ProcessWideStateCollection.Name)]
    public sealed class VascularVoxelDefectSweep
    {
        private readonly ITestOutputHelper _output;
        public VascularVoxelDefectSweep(ITestOutputHelper output) => _output = output;

        private sealed record SweepRow(string Domain, string Set, int Index, string Defects, double FluidVolMm3, double EstVolMm3,
            int FluidComps, int ShellComps, double LeakMm3, double MinObstacleMarginMm, double MinKeepInMarginMm, double Seconds);

        [Fact]
        public void RunVoxelDefectSweep()
        {
            if (!string.Equals(Environment.GetEnvironmentVariable("RUN_VASCULAR_VOXEL_SWEEP"), "1", StringComparison.Ordinal))
            {
                _output.WriteLine("Skipped: set RUN_VASCULAR_VOXEL_SWEEP=1 to run the voxel defect sweep (needs PicoGK + xvfb).");
                return;
            }

            int n = int.TryParse(Environment.GetEnvironmentVariable("VASCULAR_SWEEP_N"), out int nv) ? Math.Max(2, nv) : 30;
            float voxel = float.TryParse(Environment.GetEnvironmentVariable("VASCULAR_SWEEP_VOXEL"), NumberStyles.Float, CultureInfo.InvariantCulture, out float vv) ? vv : 0.5f;
            string tag = Environment.GetEnvironmentVariable("VASCULAR_SWEEP_TAG") is { Length: > 0 } t ? t : "dev";
            string outDir = Path.Combine(VascularGalleryAtlas.ResolveResultsDirectory(), $"voxel_sweep_{tag}");
            Directory.CreateDirectory(outDir);

            var domains = new List<VascularGalleryAtlas.Domain>
            {
                VascularGalleryAtlas.BuildStatorDomain(KV.CrossSectionProfile.Circular),
                VascularGalleryAtlas.BuildStatorDomain(KV.CrossSectionProfile.SmoothTeardrop45),
                new("Box1to6", VascularGalleryAtlas.BoxAxes, p => (VascularKernelTests.CreateBoxCoolingManifold1to6Spec(), VascularGalleryAtlas.ToOptions(p))),
                new("Plate1to16", VascularGalleryAtlas.GenericAxes, p => (VascularGalleryAtlas.CreatePlateSpreader1to16Spec(), VascularGalleryAtlas.ToOptions(p)))
            };

            var all = new List<SweepRow>();
            VascularVoxelBuilderTests.RunPicoGk(voxel, () =>
            {
                foreach (VascularGalleryAtlas.Domain d in domains)
                {
                    var samples = VascularGalleryAtlas.BuildSamples(d.Axes, 4 * n + 20);
                    int built = 0, infeasible = 0;
                    foreach (var smp in samples)
                    {
                        if (built >= n) break;
                        var (spec, opt) = d.Build(smp.Params);
                        KV.VascularNetwork net = KV.VascularEngine.Build(spec, opt);
                        if (!net.Quality.IsFeasible) { infeasible++; continue; }
                        built++;
                        all.Add(CheckDesign(d.Name, smp.Set, smp.Index, net, spec, voxel));
                    }
                    var rows = all.Where(r => r.Domain == d.Name).ToList();
                    int bad = rows.Count(r => r.Defects.Length > 0);
                    _output.WriteLine($"{d.Name}: {rows.Count} feasible designs voxelized (skipped {infeasible} infeasible), defects={bad}" +
                        (bad > 0 ? " -> " + string.Join("; ", rows.Where(r => r.Defects.Length > 0).Take(8).Select(r => $"{r.Set}#{r.Index}:{r.Defects}")) : ""));
                }
            });

            var sb = new StringBuilder("Domain,Set,Index,Defects,FluidVolMm3,EstVolMm3,FluidComps,ShellComps,LeakMm3,MinObstacleMarginMm,MinKeepInMarginMm,Seconds\n");
            foreach (SweepRow r in all)
                sb.AppendLine(string.Join(',', r.Domain, r.Set, r.Index, '"' + r.Defects + '"',
                    F(r.FluidVolMm3), F(r.EstVolMm3), r.FluidComps, r.ShellComps, F(r.LeakMm3), F(r.MinObstacleMarginMm), F(r.MinKeepInMarginMm), F(r.Seconds)));
            File.WriteAllText(Path.Combine(outDir, "voxel_sweep.csv"), sb.ToString());

            int totalBad = all.Count(r => r.Defects.Length > 0);
            File.WriteAllText(Path.Combine(outDir, "summary.txt"),
                $"designs={all.Count} defects={totalBad} voxel={voxel}\n" +
                string.Join('\n', all.GroupBy(r => r.Domain).Select(g => $"{g.Key}: n={g.Count()} defects={g.Count(r => r.Defects.Length > 0)}")));
            _output.WriteLine($"Voxel sweep: {all.Count} designs, {totalBad} with defects. Output: {outDir}");
            Assert.True(totalBad == 0, $"G2 violated: {totalBad}/{all.Count} designs pass the hard gates but ship a voxel defect (see voxel_sweep.csv).");
        }

        private static string F(double v) => v.ToString("G6", CultureInfo.InvariantCulture);

        private static SweepRow CheckDesign(string domain, string set, int index, KV.VascularNetwork net, KV.VascularProblemSpec spec, float voxel)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var defects = new List<string>();
            double fluidVol = 0, leak = 0, minObs = double.MaxValue, minKeep = double.MaxValue;
            int fluidComps = 0, shellComps = 0;
            try
            {
                using Voxels fluid = VascularVoxelBuilder.BuildFluidVoxels(net.Graph, spec);
                using Voxels shell = VascularVoxelBuilder.BuildShellVoxels(net.Graph, spec);
                var fluidTris = VascularVoxelBuilderTests.ExtractCleanTriangles(fluid);
                var shellTris = VascularVoxelBuilderTests.ExtractCleanTriangles(shell);
                if (fluidTris.Count < 100) defects.Add("FluidEmpty");
                if (shellTris.Count < 100) defects.Add("ShellEmpty");

                var fb = MeshMetrics.CountBoundaryAndNonManifoldEdges(fluidTris);
                var sb = MeshMetrics.CountBoundaryAndNonManifoldEdges(shellTris);
                if (fb != (0, 0)) defects.Add($"FluidNotWatertight({fb.Item1}/{fb.Item2})");
                if (sb != (0, 0)) defects.Add($"ShellNotWatertight({sb.Item1}/{sb.Item2})");

                fluidComps = VascularVoxelBuilderTests.CountConnectedComponents(fluidTris);
                shellComps = VascularVoxelBuilderTests.CountConnectedComponents(shellTris);
                if (fluidComps != 1) defects.Add($"FluidComponents={fluidComps}");
                if (shellComps != 1) defects.Add($"ShellComponents={shellComps}");
                if (fluidTris.Count > 0) fluidVol = MeshMetrics.Measure(fluidTris).Volume;

                using Voxels leaked = fluid.voxBoolSubtract(shell);
                var leakTris = VascularVoxelBuilderTests.ExtractCleanTriangles(leaked);
                leak = leakTris.Count > 0 ? MeshMetrics.Measure(leakTris).Volume : 0.0;
                if (leak > 0.05) defects.Add($"FluidLeaksShell({leak:F3}mm3)");

                // Outer wall vs obstacles / keep-in away from port regions (tolerance: one voxel for discretization).
                float tol = 1.0f * voxel;
                var ports = spec.Inlets.Concat(spec.Outlets).ToArray();
                foreach (StlTriangle tri in shellTris)
                {
                    foreach (Vector3 v in new[] { tri.A, tri.B, tri.C })
                    {
                        bool nearPort = false;
                        foreach (KV.VascularPort p in ports)
                        {
                            float reach = p.RadiusMm + spec.EvaluateWallThickness(p.RadiusMm) + p.StraightLeadInMm + 3.0f;
                            if (Vector3.DistanceSquared(v, p.Position) < reach * reach) { nearPort = true; break; }
                        }
                        if (nearPort) continue;
                        foreach (KV.VascularObstacleSpec obs in spec.Obstacles)
                        {
                            float margin = obs.Sdf.EvaluateDistanceAndGradient(v, out _) - obs.RequiredClearanceMm;
                            if (margin < minObs) minObs = margin;
                        }
                        float k = spec.KeepIn.EvaluateDistanceAndGradient(v, out _);
                        if (k < minKeep) minKeep = k;
                    }
                }
                if (minObs < -tol) defects.Add($"ShellIntrudesObstacle({minObs:F2}mm)");
                if (minKeep < -tol) defects.Add($"ShellLeavesKeepIn({minKeep:F2}mm)");
            }
            catch (Exception ex)
            {
                defects.Add("Exception:" + ex.GetType().Name);
            }
            sw.Stop();
            return new SweepRow(domain, set, index, string.Join('|', defects), fluidVol, net.Quality.EstimatedFluidVolumeMm3,
                fluidComps, shellComps, leak, minObs == double.MaxValue ? double.NaN : minObs, minKeep == double.MaxValue ? double.NaN : minKeep, sw.Elapsed.TotalSeconds);
        }
    }
}
