using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Xunit;

using FluidForge;
using FluidForge.Core;
using FluidForge.Solvers.Cfd;

namespace FluidForge.Tests
{
    /// <summary>
    /// Plateau stop by chunking: SU2 runs in blocks of <see cref="Su2SolverOptions.PlateauChunkIterations"/>,
    /// the stitched history is judged after each full block (fake SU2 via <c>RunSu2Override</c>).
    /// </summary>
    [Collection(ProcessWideStateCollection.Name)]
    public class Su2PlateauChunkTests
    {
        private sealed class Scenario
        {
            public Func<int, double> Cd = _ => 0.030;
            /// <summary>Global iteration at which SU2 itself stops via Cauchy (null = never).</summary>
            public int? CauchyStopAt;
            public List<string[]> Configs { get; } = new();
            private int _done;

            public (int, string, string) Run(string wd)
            {
                string[] cfg = File.ReadAllLines(Path.Combine(wd, "current_config.cfg"));
                Configs.Add(cfg);
                int iter = int.Parse(cfg.First(l => l.StartsWith("ITER=", StringComparison.Ordinal)).Substring(5).Trim(), CultureInfo.InvariantCulture);
                int rows = iter;
                if (CauchyStopAt.HasValue) rows = Math.Min(rows, Math.Max(1, CauchyStopAt.Value - _done));

                var lines = new List<string> { "\"Inner_Iter\", \"rms[Rho]\", \"CD\", \"CL\"" };
                for (int i = 0; i < rows; i++)
                {
                    lines.Add(string.Join(", ", i.ToString(CultureInfo.InvariantCulture), "-4.5",
                        Cd(_done + i).ToString("R", CultureInfo.InvariantCulture), "0.1"));
                }

                _done += rows;
                File.WriteAllLines(Path.Combine(wd, "history.csv"), lines);
                File.WriteAllText(Path.Combine(wd, "restart_flow.dat"), "restart-" + Configs.Count);
                return (0, string.Empty, string.Empty);
            }
        }

        private static (ModelRecord Record, string Dir) Solve(
            Scenario scenario, Su2SolverOptions options, int su2MaxIterations, Action<string>? inspect = null)
        {
            string dir = Path.Combine(Path.GetTempPath(), "su2_chunk_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try
            {
                string meshPath = Path.Combine(dir, "Model_Gen1_Var1.su2");
                File.WriteAllText(meshPath, "dummy");

                var solver = new Su2Solver(options)
                {
                    RunSu2Override = (wd, cores) => scenario.Run(wd)
                };

                var config = new SimulationConfig
                {
                    Su2MaxIterations = su2MaxIterations,
                    CauchyElements = 100,
                    CauchyTolerance = "1e-5",
                    IterativeToleranceFraction = 0.25f
                };
                config.MeshCalibration.Tolerance = 0.05f;

                var record = new ModelRecord { Iteration = 1, Variant = 1 };
                record.PassiveParameters["FrontalArea"] = 1000f;
                solver.Solve(meshPath, record, config, dir);
                inspect?.Invoke(dir);
                return (record, dir);
            }
            finally
            {
                if (Directory.Exists(dir)) Directory.Delete(dir, true);
            }
        }

        private static Su2SolverOptions Options(int chunk) => new()
        {
            ResultMetrics = new() { ["Drag"] = "CD" },
            AutoRestartOnDrift = true,
            MaxConvergenceRestarts = 1,
            PlateauChunkIterations = chunk
        };

        private static string Iter(string[] cfg) => cfg.First(l => l.StartsWith("ITER=", StringComparison.Ordinal));

        [Fact]
        public void Stationary_Run_Stops_After_Enough_Blocks_For_A_Plateau_Decision()
        {
            var scenario = new Scenario { Cd = i => 0.030 + 1e-7 * Math.Sin(i) };
            string[]? stitched = null;

            var (record, _) = Solve(scenario, Options(1000), su2MaxIterations: 10000,
                inspect: dir => stitched = File.ReadAllLines(Path.Combine(dir, "history.csv")));

            // A plateau needs 3 half-overlapping windows of 1000 rows = 2000 rows -> two blocks of 1000.
            Assert.Equal(2, scenario.Configs.Count);
            Assert.Contains("ITER= 1000", scenario.Configs[0]);
            Assert.DoesNotContain(scenario.Configs[0], l => l.StartsWith("RESTART_SOL=", StringComparison.Ordinal));
            Assert.Contains("ITER= 1000", scenario.Configs[1]);
            Assert.Contains("RESTART_SOL= YES", scenario.Configs[1]);
            Assert.Contains("CONV_CAUCHY_EPS= 1e-5", scenario.Configs[1]); // chunk restarts do not tighten Cauchy

            Assert.NotNull(stitched);
            Assert.Equal(2001, stitched!.Length);
            Assert.Equal("1999", Su2Solver.SplitCsvLine(stitched[^1])[0]);

            Assert.False(record.SimulationFailed);
            Assert.Equal(2000f, record.PassiveParameters["Su2_Iterations"]);
            Assert.Equal(1.0f, record.PassiveParameters["Su2_Converged"]);
            Assert.InRange(record.PassiveParameters["Drag"], 0.02999f, 0.03001f);
        }

        [Fact]
        public void Drifting_Run_Continues_In_Blocks_Until_The_Budget_And_Chunk_Restarts_Do_Not_Count_As_Drift_Restarts()
        {
            // MaxConvergenceRestarts = 1, yet 2 chunk restarts happen: the counters are separate.
            var scenario = new Scenario { Cd = i => 0.03 + 3e-4 * (i / 1000.0) };

            var (record, _) = Solve(scenario, Options(1000), su2MaxIterations: 2500);

            Assert.Equal(3, scenario.Configs.Count);
            Assert.Equal(new[] { "ITER= 1000", "ITER= 1000", "ITER= 500" }, scenario.Configs.Select(Iter));
            Assert.Equal(2500f, record.PassiveParameters["Su2_Iterations"]);
            Assert.Equal(0.0f, record.PassiveParameters["Su2_Converged"]); // slow drift is not reported as converged
        }

        [Fact]
        public void Cauchy_Stop_Inside_A_Block_Is_An_Ordinary_End()
        {
            var scenario = new Scenario { CauchyStopAt = 600 };

            var (record, _) = Solve(scenario, Options(1000), su2MaxIterations: 10000);

            Assert.Single(scenario.Configs);
            Assert.Equal(600f, record.PassiveParameters["Su2_Iterations"]);
            Assert.Equal(1.0f, record.PassiveParameters["Su2_Converged"]);
            Assert.False(record.SimulationFailed);
        }

        [Fact]
        public void Chunking_Is_Off_By_Default_And_Runs_One_Block_To_ITER()
        {
            Assert.Equal(0, new Su2SolverOptions().PlateauChunkIterations);

            var scenario = new Scenario();

            var (record, _) = Solve(scenario, Options(0), su2MaxIterations: 3000);

            Assert.Single(scenario.Configs);
            Assert.Contains("ITER= 3000", scenario.Configs[0]);
            Assert.Equal(3000f, record.PassiveParameters["Su2_Iterations"]);
        }

        [Theory]
        [InlineData(1000, 1000, false, false, 10000, 1000)]  // plain
        [InlineData(0, 1000, false, false, 10000, 0)]        // disabled
        [InlineData(1000, 0, false, false, 10000, 0)]        // no drift window => no plateau decision possible
        [InlineData(1000, 1000, true, false, 10000, 0)]      // time-accurate
        [InlineData(1000, 1000, false, true, 10000, 0)]      // control run keeps its strict single-block profile
        [InlineData(1000, 1000, false, false, 800, 0)]       // chunk would not be shorter than the budget
        [InlineData(150, 1000, false, false, 10000, 600)]    // never shorter than CauchyElements (500) + 100
        public void ResolveChunkIterations_Applies_Only_Where_A_Plateau_Stop_Is_Meaningful(
            int chunk, int driftWindow, bool unsteady, bool controlRun, int maxIterations, int expected)
        {
            var options = new Su2SolverOptions { PlateauChunkIterations = chunk, DriftWindowIterations = driftWindow };
            var config = new SimulationConfig { Su2MaxIterations = maxIterations, CauchyElements = 500 };

            Assert.Equal(expected, Su2RestartController.ResolveChunkIterations(options, config, unsteady, controlRun));
        }
    }
}
