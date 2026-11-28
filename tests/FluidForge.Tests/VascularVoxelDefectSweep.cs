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

                // Random problems (not a hand-built fixture): feasible, non-degenerate designs of the fuzz generator.
                int fuzzN = int.TryParse(Environment.GetEnvironmentVariable("VASCULAR_SWEEP_FUZZ"), out int fz) ? fz : 20;
                int fuzzDone = 0;
                for (int seed = 0; seed < 20 * Math.Max(1, fuzzN) && fuzzDone < fuzzN; seed++)
                {
                    var (spec, opt, degenerate) = VascularRobustnessFuzzTests.BuildRandomProblem(seed);
                    if (degenerate) continue;
                    KV.VascularNetwork net = KV.VascularEngine.Build(spec, opt);
                    if (!net.Quality.IsFeasible) continue;
                    fuzzDone++;
                    all.Add(CheckDesign("Fuzz", "Seed", seed, net, spec, voxel));
                }
                var fuzzRows = all.Where(r => r.Domain == "Fuzz").ToList();
                _output.WriteLine($"Fuzz: {fuzzRows.Count} feasible random designs voxelized, defects={fuzzRows.Count(r => r.Defects.Length > 0)}" +
                    string.Join("; ", fuzzRows.Where(r => r.Defects.Length > 0).Take(8).Select(r => $" Seed#{r.Index}:{r.Defects}")));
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


        /// <summary>Triangle count, signed volume and bounding-box centre of the smaller components (diagnostics for multi-component meshes).</summary>
        private static (int Significant, string Detail) DescribeComponents(IReadOnlyList<StlTriangle> tris)
        {
            var key = new Dictionary<(int, int, int), int>();
            var parent = new List<int>();
            int Id(Vector3 v)
            {
                var k = (BitConverter.SingleToInt32Bits(v.X == 0f ? 0f : v.X), BitConverter.SingleToInt32Bits(v.Y == 0f ? 0f : v.Y), BitConverter.SingleToInt32Bits(v.Z == 0f ? 0f : v.Z));
                if (!key.TryGetValue(k, out int id)) { id = parent.Count; key[k] = id; parent.Add(id); }
                return id;
            }
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            var ids = new (int, int, int)[tris.Count];
            for (int i = 0; i < tris.Count; i++)
            {
                ids[i] = (Id(tris[i].A), Id(tris[i].B), Id(tris[i].C));
                int ra = Find(ids[i].Item1), rb = Find(ids[i].Item2), rc = Find(ids[i].Item3);
                if (ra != rb) parent[ra] = rb;
                rb = Find(ids[i].Item2); if (rc != rb) parent[rc] = rb;
            }
            var groups = new Dictionary<int, List<StlTriangle>>();
            for (int i = 0; i < tris.Count; i++)
            {
                int r = Find(ids[i].Item1);
                if (!groups.TryGetValue(r, out var l)) groups[r] = l = new List<StlTriangle>();
                l.Add(tris[i]);
            }
            const int minSignificantTriangles = 100;
            int significant = groups.Values.Count(g => g.Count >= minSignificantTriangles);
            string detail = string.Join(";", groups.Values.OrderByDescending(g => g.Count).Where(g => g.Count >= minSignificantTriangles).Skip(1).Take(4).Select(g =>
            {
                Vector3 mn = new(float.MaxValue), mx = new(float.MinValue);
                foreach (var t in g) foreach (var v in new[] { t.A, t.B, t.C }) { mn = Vector3.Min(mn, v); mx = Vector3.Max(mx, v); }
                Vector3 c = 0.5f * (mn + mx), sz = mx - mn;
                return $"tri={g.Count} vol={MeshMetrics.Measure(g).SignedVolume:F1} c=({c.X:F0},{c.Y:F0},{c.Z:F0}) size=({sz.X:F1},{sz.Y:F1},{sz.Z:F1})";
            }));
            return (significant, detail);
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
                // Marching-cubes leaves zero-volume closed "dust" islands (12-20 triangles, <= 1 voxel) in the shell mesh; they are
                // reported (ShellComps column) but only components with real size count as a defect.
                (int significant, string detail) = DescribeComponents(shellTris);
                if (significant != 1) defects.Add($"ShellSignificantComponents={significant}[{detail}]");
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
