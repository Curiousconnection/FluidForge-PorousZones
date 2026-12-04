using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using FluidForge.Core;

namespace FluidForge.Solvers.Su2
{
    /// <summary>
    /// Parameters of the long-window drift/plateau analysis of an SU2 <c>history.csv</c>.
    /// One history row is treated as one iteration.
    /// </summary>
    public sealed record Su2PlateauOptions
    {
        /// <summary>Length of one analysis window in rows (iterations). Should be at least 1000 so that limit cycles average out.</summary>
        public int WindowRows { get; init; } = 1000;

        /// <summary>Number of consecutive (half-overlapping) windows that must all be stationary.</summary>
        public int ConsecutiveWindows { get; init; } = 3;

        /// <summary>Allowed linear drift per 1000 iterations, relative to the window mean (<c>rtol * |mean| + atol</c>).</summary>
        public float SlopeRtolPer1000 { get; init; } = 2e-4f;

        /// <summary>Factor applied to the metric's absolute tolerance floor (see <see cref="MetricTolerance"/>).</summary>
        public float AbsoluteScale { get; init; } = 1f;

        /// <summary>
        /// Peak-to-peak range of the newest window (relative to its mean, plus the absolute tolerance) below which a
        /// decaying oscillation no longer matters for the mean.
        /// </summary>
        public float SettlingRangeRtol { get; init; } = 0.01f;

        /// <summary>
        /// The run counts as still settling while the range of the newest window is below this fraction of the range of
        /// the oldest inspected window. A limit cycle keeps its amplitude (ratio ~ 1) and passes.
        /// </summary>
        public float SettlingDecayRatio { get; init; } = 0.5f;

        /// <summary>Shift between consecutive windows in rows.</summary>
        public int StepRows => Math.Max(1, WindowRows / 2);

        /// <summary>Smallest history length (rows) for which a plateau can be assessed.</summary>
        public int MinRows => Math.Max(1, WindowRows) + (Math.Max(1, ConsecutiveWindows) - 1) * StepRows;
    }

    /// <summary>Outcome of <see cref="Su2PlateauDetector.ShouldStopOnPlateau"/>.</summary>
    /// <param name="Plateau">True if all monitored metrics are stationary over all inspected windows.</param>
    /// <param name="Rows">Number of history rows that were analysed.</param>
    /// <param name="Reason">Human-readable explanation (first failing check, or the confirmation).</param>
    public sealed record Su2PlateauVerdict(bool Plateau, int Rows, string Reason);

    /// <summary>
    /// Statistics of one analysis window.
    /// </summary>
    /// <param name="Mean">Window mean.</param>
    /// <param name="SlopePer1000">Least-squares slope in metric units per 1000 rows.</param>
    /// <param name="SlopeSignificant">
    /// Whether the slope is statistically significant (batch-mean test, see
    /// <see cref="ConvergenceStatistics.BatchStatistics"/>). A limit cycle that does not fit a whole number of periods
    /// into the window produces a spurious but insignificant slope.
    /// </param>
    /// <param name="MeanStdError">Standard error of the window mean from batch scatter (0 if unavailable).</param>
    public readonly record struct Su2WindowStats(double Mean, double SlopePer1000, bool SlopeSignificant, double MeanStdError);

    /// <summary>
    /// Pure functions for slow-drift detection and plateau recognition on SU2 history series (no I/O).
    ///
    /// <para>
    /// SU2's Cauchy criterion compares short windows: a slow smooth drift passes it as "converged", while a limit cycle
    /// (or a quantity with set point ~ 0, such as CL at 0 deg) never reaches a tight threshold and the run continues
    /// to <c>ITER</c> although the target value froze long ago. Both are judged here on <b>long windows</b> instead:
    /// drift is the linear slope per 1000 iterations against <c>rtol * |mean| + atol</c>, and a plateau means that the
    /// sliding window mean is stationary and the slope is not significant for several consecutive windows.
    /// </para>
    /// </summary>
    public static class Su2PlateauDetector
    {
        /// <summary>
        /// Least-squares statistics of <paramref name="count"/> values starting at <paramref name="start"/>.
        /// </summary>
        public static Su2WindowStats AnalyzeWindow(IReadOnlyList<float> values, int start, int count)
        {
            if (values == null) throw new ArgumentNullException(nameof(values));
            if (count < 2 || start < 0 || start + count > values.Count)
                throw new ArgumentOutOfRangeException(nameof(count), "Window exceeds the series.");

            double sum = 0;
            for (int i = 0; i < count; i++) sum += values[start + i];
            double mean = sum / count;

            double centre = (count - 1) / 2.0;
            double sxy = 0, sxx = 0;
            for (int i = 0; i < count; i++)
            {
                double x = i - centre;
                sxy += x * (values[start + i] - mean);
                sxx += x * x;
            }

            double slopePer1000 = sxx > 0 ? sxy / sxx * 1000.0 : 0.0;

            var slice = new float[count];
            for (int i = 0; i < count; i++) slice[i] = values[start + i];

            // Without a batch statistic the slope cannot be called insignificant: stay conservative.
            bool significant = true;
            double standardError = 0.0;
            if (ConvergenceStatistics.BatchStatistics(slice, out double se, out bool sig))
            {
                significant = sig;
                standardError = double.IsFinite(se) ? se : 0.0;
            }

            return new Su2WindowStats(mean, slopePer1000, significant, standardError);
        }

        /// <summary>
        /// Whether a window drifts: its slope per 1000 iterations is statistically significant <b>and</b> exceeds
        /// <c>slopeRtolPer1000 * |mean| + atol</c>.
        /// </summary>
        public static bool IsDrifting(Su2WindowStats stats, float slopeRtolPer1000, float atol)
        {
            double tolerance = Math.Max(slopeRtolPer1000, 0f) * Math.Abs(stats.Mean) + Math.Max(atol, 0f);
            return stats.SlopeSignificant && Math.Abs(stats.SlopePer1000) > tolerance;
        }

        /// <summary>
        /// Oscillation alarm with an absolute floor: the peak-to-peak range must exceed
        /// <c>rtol * |mean| + atol</c>. For a set point near zero (CL at 0 deg) the relative range is meaningless
        /// (+-900 %), so the absolute tolerance decides.
        /// </summary>
        public static bool ExceedsOscillationTolerance(double peakToPeak, double mean, float rtol, float atol)
            => peakToPeak > Math.Max(rtol, 0f) * Math.Abs(mean) + Math.Max(atol, 0f);

        /// <summary>
        /// Decides whether an SU2 run can be stopped because all monitored metrics reached a plateau:
        /// for <see cref="Su2PlateauOptions.ConsecutiveWindows"/> consecutive windows (shifted by half a window)
        /// <list type="bullet">
        /// <item>no window drifts (<see cref="IsDrifting"/>), and</item>
        /// <item>the sliding window mean stays within <c>rtol * step/1000 * |mean| + atol</c> plus three standard errors
        /// of the batch scatter, and</item>
        /// <item>no large oscillation is still decaying (<see cref="Su2PlateauOptions.SettlingDecayRatio"/>): its mean and
        /// slope can look stationary within their own wide scatter although the value is not settled.</item>
        /// </list>
        /// Limit cycles pass (their slope is insignificant, their window means coincide); slow smooth drift and
        /// runs that are still settling do not.
        /// </summary>
        /// <param name="seriesByMetric">Metric name -> full history series (one value per iteration).</param>
        /// <param name="options">Window length, number of windows, and drift threshold.</param>
        /// <param name="absoluteOverrides"><c>MeshCalibration.AbsoluteTolerances</c> (may be null).</param>
        /// <param name="endRow">Evaluate only the first <paramref name="endRow"/> rows (default: all).</param>
        public static Su2PlateauVerdict ShouldStopOnPlateau(
            IReadOnlyDictionary<string, IReadOnlyList<float>> seriesByMetric,
            Su2PlateauOptions options,
            IReadOnlyDictionary<string, float>? absoluteOverrides = null,
            int? endRow = null)
        {
            if (seriesByMetric == null) throw new ArgumentNullException(nameof(seriesByMetric));
            if (options == null) throw new ArgumentNullException(nameof(options));
            if (seriesByMetric.Count == 0)
                return new Su2PlateauVerdict(false, 0, "No metric series available.");

            int windows = Math.Max(1, options.ConsecutiveWindows);
            int step = options.StepRows;
            int rowsAnalysed = 0;

            foreach (KeyValuePair<string, IReadOnlyList<float>> entry in seriesByMetric)
            {
                IReadOnlyList<float> series = entry.Value;
                int n = Math.Min(series.Count, endRow ?? int.MaxValue);
                rowsAnalysed = Math.Max(rowsAnalysed, n);

                if (options.WindowRows < 20 || n < options.MinRows)
                    return new Su2PlateauVerdict(false, n,
                        $"History too short for a plateau decision ({n} rows, need {options.MinRows}).");

                float atol = MetricTolerance.AbsoluteFor(entry.Key, absoluteOverrides) * Math.Max(options.AbsoluteScale, 0f);
                var stats = new Su2WindowStats[windows];

                for (int j = 0; j < windows; j++)
                {
                    int end = n - j * step;
                    int start = end - options.WindowRows;
                    for (int i = start; i < end; i++)
                    {
                        if (!float.IsFinite(series[i]))
                            return new Su2PlateauVerdict(false, n, $"{entry.Key}: non-finite value in history.");
                    }

                    stats[j] = AnalyzeWindow(series, start, options.WindowRows);

                    if (IsDrifting(stats[j], options.SlopeRtolPer1000, atol))
                    {
                        return new Su2PlateauVerdict(false, n,
                            $"{entry.Key}: still drifting by {Fmt(stats[j].SlopePer1000)} per 1000 iterations "
                            + $"(allowed {Fmt(options.SlopeRtolPer1000 * Math.Abs(stats[j].Mean) + atol)}).");
                    }

                    if (j > 0)
                    {
                        double shift = Math.Abs(stats[j - 1].Mean - stats[j].Mean);
                        double allowed = options.SlopeRtolPer1000 * (step / 1000.0) * Math.Abs(stats[j].Mean) + atol
                            + 3.0 * Math.Sqrt(stats[j - 1].MeanStdError * stats[j - 1].MeanStdError
                                              + stats[j].MeanStdError * stats[j].MeanStdError);
                        if (shift > allowed)
                        {
                            return new Su2PlateauVerdict(false, n,
                                $"{entry.Key}: sliding window mean moved by {Fmt(shift)} (allowed {Fmt(allowed)}).");
                        }
                    }
                }

                if (windows > 1)
                {
                    double newest = PeakToPeak(series, n - options.WindowRows, options.WindowRows);
                    double oldest = PeakToPeak(series, n - (windows - 1) * step - options.WindowRows, options.WindowRows);
                    if (ExceedsOscillationTolerance(newest, stats[0].Mean, options.SettlingRangeRtol, atol)
                        && newest < options.SettlingDecayRatio * oldest)
                    {
                        return new Su2PlateauVerdict(false, n,
                            $"{entry.Key}: oscillation is still decaying (range {Fmt(oldest)} -> {Fmt(newest)}).");
                    }
                }
            }

            return new Su2PlateauVerdict(true, rowsAnalysed,
                $"All metrics stationary over {windows} consecutive windows of {options.WindowRows} iterations.");
        }

        /// <summary>
        /// Scans the history in steps of <paramref name="scanStepRows"/> and returns the first row count at which
        /// <see cref="ShouldStopOnPlateau"/> would have stopped the run, or <c>null</c> if it never would.
        /// </summary>
        public static int? FindFirstPlateauRow(
            IReadOnlyDictionary<string, IReadOnlyList<float>> seriesByMetric,
            Su2PlateauOptions options,
            IReadOnlyDictionary<string, float>? absoluteOverrides = null,
            int scanStepRows = 250)
        {
            if (seriesByMetric == null || seriesByMetric.Count == 0) return null;

            int total = seriesByMetric.Values.Min(s => s.Count);
            int step = Math.Max(1, scanStepRows);
            for (int end = options.MinRows; end <= total; end += step)
            {
                if (ShouldStopOnPlateau(seriesByMetric, options, absoluteOverrides, end).Plateau)
                    return end;
            }

            return total >= options.MinRows && ShouldStopOnPlateau(seriesByMetric, options, absoluteOverrides, total).Plateau
                ? total
                : null;
        }

        /// <summary>
        /// Reads the columns of <paramref name="metricColumns"/> (metric name -> history column) from
        /// <c>history.csv</c> lines into one series per metric. Metrics whose column is missing are omitted.
        /// </summary>
        public static Dictionary<string, IReadOnlyList<float>> ParseSeries(
            string[] lines, IReadOnlyDictionary<string, string> metricColumns)
        {
            var result = new Dictionary<string, IReadOnlyList<float>>(StringComparer.OrdinalIgnoreCase);
            if (lines == null || metricColumns == null) return result;

            string[] valid = lines.Where(l => !string.IsNullOrWhiteSpace(l)).ToArray();
            if (valid.Length < 2) return result;

            string[] headers = Su2DiagnosticsExtractor.SplitCsvLine(valid[0]);
            string[][] rows = valid.Skip(1).Select(Su2DiagnosticsExtractor.SplitCsvLine).ToArray();

            foreach (KeyValuePair<string, string> entry in metricColumns)
            {
                string metric = (entry.Key ?? string.Empty).Trim();
                string column = (entry.Value ?? string.Empty).Trim();
                if (metric.Length == 0 || column.Length == 0) continue;

                int index = Su2DiagnosticsExtractor.FindColumn(headers, column, out _);
                if (index < 0) continue;

                var values = new List<float>(rows.Length);
                foreach (string[] row in rows)
                {
                    if (index < row.Length
                        && float.TryParse(row[index], NumberStyles.Float, CultureInfo.InvariantCulture, out float v)
                        && float.IsFinite(v))
                    {
                        values.Add(v);
                    }
                }

                result[metric] = values;
            }

            return result;
        }

        private static double PeakToPeak(IReadOnlyList<float> values, int start, int count)
        {
            float min = float.MaxValue, max = float.MinValue;
            for (int i = start; i < start + count; i++)
            {
                min = Math.Min(min, values[i]);
                max = Math.Max(max, values[i]);
            }

            return (double)max - min;
        }

        private static string Fmt(double value) => value.ToString("0.###e+0", CultureInfo.InvariantCulture);
    }
}
