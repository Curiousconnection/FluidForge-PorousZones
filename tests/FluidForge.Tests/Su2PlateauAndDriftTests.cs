using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using FluidForge.Solvers.Su2;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>
    /// Long-window drift detection (linear slope per 1000 iterations), plateau recognition, and the
    /// absolute oscillation tolerance, on synthetic SU2 histories.
    /// </summary>
    public class Su2PlateauAndDriftTests
    {
        private static string[] History(int rows, Func<int, double> cd, Func<int, double>? cl = null)
        {
            var lines = new List<string> { cl == null ? "\"Inner_Iter\",\"CD\"" : "\"Inner_Iter\",\"CD\",\"CL\"" };
            for (int i = 0; i < rows; i++)
            {
                string row = i.ToString(CultureInfo.InvariantCulture) + "," + cd(i).ToString("R", CultureInfo.InvariantCulture);
                if (cl != null) row += "," + cl(i).ToString("R", CultureInfo.InvariantCulture);
                lines.Add(row);
            }
            return lines.ToArray();
        }

        private static Su2HistoryResult Evaluate(string[] lines, int driftWindowRows = 1000, params string[] columns)
            => Su2HistoryAnalyzer.Evaluate(lines, new Su2HistoryOptions(30000, 300, columns.Length > 0 ? columns : new[] { "CD" })
            {
                DriftWindowRows = driftWindowRows
            });

        private static readonly IReadOnlyDictionary<string, string> DragOnly = new Dictionary<string, string> { ["Drag"] = "CD" };

        // Judge settings as in a run: iterative error = 25 % of a 1 % mesh tolerance, atol scaled by the same fraction.
        private static Su2ConvergenceVerdict Judge(Su2HistoryResult history)
            => Su2ConvergenceJudge.Judge(history, DragOnly, relativeTolerance: 0.0025f, absoluteScale: 0.25f, absoluteOverrides: null);

        private static Dictionary<string, IReadOnlyList<float>> Series(string name, int rows, Func<int, double> f)
            => new(StringComparer.OrdinalIgnoreCase) { [name] = Enumerable.Range(0, rows).Select(i => (float)f(i)).ToArray() };

        // ---------------------------------------------------------------------------------------------
        // (b) Drift via linear slope of a long window
        // ---------------------------------------------------------------------------------------------

        [Fact]
        public void Slow_Smooth_Drift_Passes_The_Short_Window_But_Not_The_Long_Window_Slope()
        {
            // 1e-3 relative drift per 1000 iterations: invisible within a 300-row Cauchy-sized window.
            string[] lines = History(3000, i => 0.1 + 1e-4 * (i / 1000.0));

            Su2ConvergenceVerdict shortWindowOnly = Judge(Evaluate(lines, driftWindowRows: 0));
            Assert.True(shortWindowOnly.Converged, "Precondition: the short window alone reports convergence.");

            Su2HistoryResult history = Evaluate(lines);
            Su2ConvergenceVerdict verdict = Judge(history);

            Assert.Equal(1000, history.DriftWindowRows);
            Assert.Equal(1e-4f, history.DriftSlopePer1000["CD"], 6);
            Assert.False(verdict.Converged);
            Assert.True(verdict.WorstNormalized > 1f);
        }

        [Fact]
        public void Slope_Within_Tolerance_Is_Converged()
        {
            // 1e-5 per 1000 iterations is below 2e-4 * 0.1 + atol.
            Su2ConvergenceVerdict verdict = Judge(Evaluate(History(3000, i => 0.1 + 1e-5 * (i / 1000.0))));

            Assert.True(verdict.Converged);
        }

        [Fact]
        public void History_Shorter_Than_The_Long_Window_Is_Judged_By_The_Short_Window_Only()
        {
            Su2HistoryResult history = Evaluate(History(800, i => 0.1 + 1e-3 * (i / 1000.0)));

            Assert.Equal(0, history.DriftWindowRows);
            Assert.Empty(history.DriftSlopePer1000);
        }

        [Fact]
        public void Limit_Cycle_Is_Not_Reported_As_Drift()
        {
            // +-1 % oscillation, period 61 iterations, no net drift.
            string[] lines = History(4000, i => 0.1 * (1.0 + 0.01 * Math.Sin(2 * Math.PI * i / 61.0)));

            Su2HistoryResult history = Evaluate(lines);
            Su2ConvergenceVerdict verdict = Judge(history);

            Assert.True(verdict.Converged, $"worst={verdict.WorstMetric} {verdict.WorstNormalized}");
        }

        // ---------------------------------------------------------------------------------------------
        // (d) Plateau decision
        // ---------------------------------------------------------------------------------------------

        [Fact]
        public void Stationary_Series_Is_A_Plateau()
        {
            var series = Series("Drag", 3000, i => 0.1 + 1e-7 * Math.Sin(i));

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.True(verdict.Plateau, verdict.Reason);
        }

        [Fact]
        public void Limit_Cycle_Is_A_Plateau()
        {
            var series = Series("Drag", 5000, i => 0.1 * (1.0 + 0.01 * Math.Sin(2 * Math.PI * i / 61.0)));

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.True(verdict.Plateau, verdict.Reason);
        }

        [Fact]
        public void Limit_Cycle_With_Spurious_Slope_Is_A_Plateau_Because_The_Slope_Is_Not_Significant()
        {
            // Unknown metric => atol 0, so the tolerance is only 2e-4 * |mean|. The least-squares slope of a 4 % cycle
            // over a window that does not hold a whole number of periods exceeds that (spurious), but it is not
            // statistically significant. (Periods close to the batch length alias into a significant slope; the decision
            // is then conservative - no early stop - never premature.)
            var series = Series("Custom", 5000, i => 0.1 * (1.0 + 0.04 * Math.Sin(2 * Math.PI * i / 23.0)));

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.True(verdict.Plateau, verdict.Reason);
        }

        [Fact]
        public void Slow_Drift_Is_Not_A_Plateau()
        {
            var series = Series("Drag", 5000, i => 0.1 + 5e-4 * (i / 1000.0));

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.False(verdict.Plateau);
            Assert.Contains("drifting", verdict.Reason, StringComparison.Ordinal);
        }

        [Fact]
        public void Still_Settling_Series_Is_Not_A_Plateau()
        {
            var series = Series("Drag", 4000, i => 0.1 + 0.05 * Math.Exp(-i / 800.0));

            Assert.False(Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions()).Plateau);
        }

        [Fact]
        public void Decaying_Oscillation_Is_Not_A_Plateau_Until_It_Is_Small()
        {
            // The mean is constant; only the amplitude decays (start-up transient of a 2D airfoil).
            Dictionary<string, IReadOnlyList<float>> Decay(int rows) => Series("Drag", rows,
                i => 0.1 * (1.0 + 3.0 * Math.Exp(-i / 500.0) * Math.Sin(2 * Math.PI * i / 23.0)));

            Su2PlateauVerdict early = Su2PlateauDetector.ShouldStopOnPlateau(Decay(2500), new Su2PlateauOptions());
            Su2PlateauVerdict late = Su2PlateauDetector.ShouldStopOnPlateau(Decay(6000), new Su2PlateauOptions());

            Assert.False(early.Plateau);
            Assert.Contains("decaying", early.Reason, StringComparison.Ordinal);
            Assert.True(late.Plateau, late.Reason);
        }

        [Fact]
        public void Large_Limit_Cycle_With_Constant_Amplitude_Is_A_Plateau()
        {
            var series = Series("Drag", 5000, i => 0.1 * (1.0 + 0.1 * Math.Sin(2 * Math.PI * i / 23.0)));

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.True(verdict.Plateau, verdict.Reason);
        }

        [Fact]
        public void Too_Short_History_Is_Not_A_Plateau()
        {
            var series = Series("Drag", 1500, _ => 0.1);

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.False(verdict.Plateau);
            Assert.Contains("too short", verdict.Reason, StringComparison.Ordinal);
        }

        [Fact]
        public void All_Metrics_Must_Be_Stationary()
        {
            var series = new Dictionary<string, IReadOnlyList<float>>
            {
                ["Drag"] = Enumerable.Repeat(0.1f, 4000).ToArray(),
                ["Lift"] = Enumerable.Range(0, 4000).Select(i => 0.3f + 0.01f * (i / 1000f)).ToArray()
            };

            Su2PlateauVerdict verdict = Su2PlateauDetector.ShouldStopOnPlateau(series, new Su2PlateauOptions());

            Assert.False(verdict.Plateau);
            Assert.Contains("Lift", verdict.Reason, StringComparison.Ordinal);
        }

        [Fact]
        public void FindFirstPlateauRow_Reports_The_Earliest_Plateau_Of_A_Run_That_Settles_Early()
        {
            // Transient decays within ~1500 iterations, afterwards the value is frozen for the remaining 8500 rows.
            var series = Series("Drag", 10000, i => 0.1 + 0.05 * Math.Exp(-i / 200.0));

            int? row = Su2PlateauDetector.FindFirstPlateauRow(series, new Su2PlateauOptions());

            Assert.NotNull(row);
            Assert.InRange(row!.Value, new Su2PlateauOptions().MinRows, 5000);
        }

        [Fact]
        public void FindFirstPlateauRow_Is_Null_For_A_Drifting_Run()
        {
            var series = Series("Drag", 6000, i => 0.1 + 1e-3 * (i / 1000.0));

            Assert.Null(Su2PlateauDetector.FindFirstPlateauRow(series, new Su2PlateauOptions()));
        }

        [Fact]
        public void ParseSeries_Reads_Configured_Columns_From_History_Lines()
        {
            string[] lines = History(50, i => 0.1 + i, i => -i);

            var series = Su2PlateauDetector.ParseSeries(lines, new Dictionary<string, string> { ["Drag"] = "CD", ["Lift"] = "CL", ["Missing"] = "CMz" });

            Assert.Equal(new[] { "Drag", "Lift" }, series.Keys.OrderBy(k => k));
            Assert.Equal(50, series["Drag"].Count);
            Assert.Equal(-49f, series["Lift"][49]);
        }

        // ---------------------------------------------------------------------------------------------
        // (c) Absolute oscillation tolerance for set point ~ 0
        // ---------------------------------------------------------------------------------------------

        [Fact]
        public void Lift_Near_Zero_Does_Not_Trigger_The_Vortex_Shedding_Alarm()
        {
            // CL(0 deg): mean ~1e-4, peak-to-peak 2e-3 => relative oscillation > +-1000 %, but physically nothing.
            string[] lines = History(2000, _ => 0.02, i => 1e-4 + 1e-3 * Math.Sin(2 * Math.PI * i / 40.0));
            Su2HistoryResult history = Evaluate(lines, 1000, "CD", "CL");

            Assert.True(history.OscillationAmplitude["CL"] > 0.05f, "Precondition: the relative oscillation is huge.");
            Assert.False(Su2DiagnosticsExtractor.OscillationAlarm(history, "Lift", "CL", 0.05f, absoluteOverrides: null));
        }

        [Fact]
        public void Large_Absolute_Oscillation_Still_Triggers_The_Alarm()
        {
            string[] lines = History(2000, i => 0.1 * (1.0 + 0.2 * Math.Sin(2 * Math.PI * i / 80.0)));
            Su2HistoryResult history = Evaluate(lines);

            Assert.True(Su2DiagnosticsExtractor.OscillationAlarm(history, "Drag", "CD", 0.05f, absoluteOverrides: null));
        }

        [Theory]
        [InlineData(2e-3, 1e-4, 0.05, 5e-3, false)]   // set point ~ 0: absolute floor decides
        [InlineData(2e-2, 1e-1, 0.05, 1e-4, true)]    // 20 % of the mean
        [InlineData(4e-3, 1e-1, 0.05, 0.0, false)]    // 4 % < 5 %
        public void ExceedsOscillationTolerance_Uses_Relative_Plus_Absolute_Tolerance(
            double peakToPeak, double mean, float rtol, float atol, bool expected)
        {
            Assert.Equal(expected, Su2PlateauDetector.ExceedsOscillationTolerance(peakToPeak, mean, rtol, atol));
        }

        // ---------------------------------------------------------------------------------------------
        // (a) CONV_FIELD
        // ---------------------------------------------------------------------------------------------

        [Fact]
        public void ConvergenceField_Auto_Monitors_Drag_And_Lift_When_Both_Are_Result_Metrics()
        {
            var options = new Su2SolverOptions { ResultMetrics = new() { ["Drag"] = "CD", ["Lift"] = "CL" } };

            Assert.Equal("(DRAG, LIFT)", Su2ConfigGenerator.ResolveConvergenceField(options));
        }

        [Fact]
        public void ConvergenceField_Auto_Is_Drag_For_The_Default_Result_Metrics()
        {
            Assert.Equal("DRAG", Su2ConfigGenerator.ResolveConvergenceField(new Su2SolverOptions()));
        }

        [Theory]
        [InlineData("DRAG", "DRAG")]
        [InlineData("LIFT", "LIFT")]
        [InlineData("DRAG, LIFT", "(DRAG, LIFT)")]
        [InlineData("(DRAG,LIFT)", "(DRAG, LIFT)")]
        [InlineData("   ", "DRAG")]
        public void ConvergenceField_Explicit_Values_Are_Normalized(string configured, string expected)
        {
            var options = new Su2SolverOptions { ConvergenceField = configured };

            Assert.Equal(expected, Su2ConfigGenerator.ResolveConvergenceField(options));
        }
    }
}
