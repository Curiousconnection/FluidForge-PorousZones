using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace FluidForge.Core
{
    /// <summary>Wall treatment regime of a run, derived from the median y+.</summary>
    public enum WallRegime
    {
        Unknown,
        /// <summary>First cell in the viscous sublayer (median y+ below 5).</summary>
        Resolved,
        /// <summary>Buffer layer (median y+ 5..15): least accurate for wall functions and low-Re treatment.</summary>
        Buffer,
        /// <summary>Wall function regime (median y+ from 15 on).</summary>
        WallFunction
    }

    /// <summary>Result of one probe design (one set of parameters) on one mesh/solver setting.</summary>
    public sealed record CalibrationProbeResult(
        bool Valid,
        string? FailReason,
        IReadOnlyDictionary<string, float> Values,
        IReadOnlyDictionary<string, float> Uncertainty,
        WallRegime Regime,
        float YPlusMedian,
        int MeshCells,
        double DurationSeconds);

    /// <summary>Verdict for one calibration candidate compared with the fine reference.</summary>
    public sealed record RankingVerdict(
        bool Accepted,
        IReadOnlyList<string> Reasons,
        float MaxAbsoluteDeviation,
        float MaxRankingDeviation,
        bool RankingChecked);

    /// <summary>
    /// Pure decision logic of the ranking calibration: a cheaper setting is accepted when it reproduces the DIFFERENCES between
    /// designs (optimization only needs comparable variants) and stays physically plausible. A constant offset to the reference
    /// is harmless up to the plausibility limit.
    /// </summary>
    public static class RankingCalibrationEvaluator
    {
        /// <summary>Pseudo metric: the project's fitness takes part in the ranking check, not in the plausibility check.</summary>
        public const string FitnessMetric = "Fitness";

        public const float BufferLowerYPlus = 5f;
        public const float WallFunctionLowerYPlus = 15f;

        /// <summary>Regimes count as different only if the median y+ also differs by more than this factor.</summary>
        public const float RegimeYPlusRatio = 2f;

        public static WallRegime ClassifyRegime(float yPlusMedian)
        {
            if (!float.IsFinite(yPlusMedian) || yPlusMedian <= 0f) return WallRegime.Unknown;
            if (yPlusMedian < BufferLowerYPlus) return WallRegime.Resolved;
            return yPlusMedian < WallFunctionLowerYPlus ? WallRegime.Buffer : WallRegime.WallFunction;
        }

        /// <summary>
        /// Compares a candidate with the reference. Both lists hold the same probe designs in the same order (index 0 = base).
        /// </summary>
        /// <param name="maxAbsoluteDeviation">Plausibility limit per probe and metric, relative (0.10 = 10 %).</param>
        /// <param name="maxRankingDeviation">
        /// Allowed error of a design-to-design difference, relative to the largest reference difference of that metric (0.25 = 25 %).
        /// </param>
        public static RankingVerdict Evaluate(
            IReadOnlyList<CalibrationProbeResult> reference,
            IReadOnlyList<CalibrationProbeResult> candidate,
            IReadOnlyList<string> metrics,
            float maxAbsoluteDeviation,
            float maxRankingDeviation,
            IReadOnlyDictionary<string, float>? absoluteTolerances = null)
        {
            ArgumentNullException.ThrowIfNull(reference);
            ArgumentNullException.ThrowIfNull(candidate);
            ArgumentNullException.ThrowIfNull(metrics);
            if (reference.Count == 0 || reference.Count != candidate.Count)
                throw new ArgumentException("Reference and candidate must contain the same, non-empty set of probes.");

            var reasons = new List<string>();
            float maxAbs = 0f;
            float maxRank = 0f;

            for (int i = 0; i < candidate.Count; i++)
            {
                if (!candidate[i].Valid)
                    reasons.Add($"{ProbeName(i)} failed ({candidate[i].FailReason ?? "unknown reason"})");
            }
            if (reasons.Count > 0)
                return new RankingVerdict(false, reasons, float.NaN, float.NaN, false);

            // 1. Same wall treatment regime as the reference in every probe.
            for (int i = 0; i < candidate.Count; i++)
            {
                WallRegime r = reference[i].Regime;
                WallRegime c = candidate[i].Regime;
                float ratio = candidate[i].YPlusMedian / MathF.Max(reference[i].YPlusMedian, 1e-6f);
                bool farApart = ratio > RegimeYPlusRatio || ratio < 1f / RegimeYPlusRatio; // no hard edge at 5 / 15
                if (r != WallRegime.Unknown && c != WallRegime.Unknown && r != c && farApart)
                {
                    reasons.Add(
                        $"{ProbeName(i)}: wall regime {c} (median y+ {F(candidate[i].YPlusMedian)}) differs from the reference {r} (median y+ {F(reference[i].YPlusMedian)})");
                }
            }

            // 2. Plausibility: absolute values close enough to the reference.
            foreach (string metric in metrics)
            {
                for (int i = 0; i < candidate.Count; i++)
                {
                    if (!TryGet(reference[i], metric, out float qr)) continue;
                    if (!TryGet(candidate[i], metric, out float qc))
                    {
                        reasons.Add($"{ProbeName(i)}: metric '{metric}' missing");
                        continue;
                    }

                    float floor = MetricTolerance.AbsoluteFor(metric, absoluteTolerances);
                    float normalized = MetricTolerance.Normalized(qc, qr, maxAbsoluteDeviation, floor);
                    float relative = MathF.Abs(qr) > floor ? MetricTolerance.Relative(qc, qr) : 0f;
                    if (float.IsFinite(relative)) maxAbs = MathF.Max(maxAbs, relative);
                    if (normalized > 1f)
                    {
                        reasons.Add(
                            $"{ProbeName(i)}: {metric} deviates {F(relative * 100f)} % from the reference (allowed {F(maxAbsoluteDeviation * 100f)} %)");
                    }
                }
            }

            // 3. Ranking: differences between designs are reproduced.
            bool rankingChecked = false;
            if (candidate.Count >= 2)
            {
                foreach (string metric in metrics.Append(FitnessMetric))
                {
                    if (!CheckRanking(reference, candidate, metric, maxRankingDeviation, absoluteTolerances, reasons, ref maxRank))
                        continue;
                    rankingChecked = true;
                }
            }

            return new RankingVerdict(reasons.Count == 0, reasons, maxAbs, maxRank, rankingChecked);
        }

        /// <returns>True when the metric discriminates between the probes (differences above noise) and was checked.</returns>
        private static bool CheckRanking(
            IReadOnlyList<CalibrationProbeResult> reference,
            IReadOnlyList<CalibrationProbeResult> candidate,
            string metric,
            float maxRankingDeviation,
            IReadOnlyDictionary<string, float>? absoluteTolerances,
            List<string> reasons,
            ref float maxRank)
        {
            int n = reference.Count;
            if (Enumerable.Range(0, n).Any(i => !TryGet(reference[i], metric, out _) || !TryGet(candidate[i], metric, out _)))
                return false;

            float floor = metric == FitnessMetric ? 0f : MetricTolerance.AbsoluteFor(metric, absoluteTolerances);
            float Noise(IReadOnlyList<CalibrationProbeResult> set, int i, int j)
            {
                float Part(int k)
                {
                    set[k].Values.TryGetValue(metric, out float v);
                    set[k].Uncertainty.TryGetValue(metric, out float u);
                    return MathF.Abs(v) * u;
                }
                return MathF.Max(Part(i) + Part(j), floor);
            }

            float scale = 0f;
            for (int i = 0; i < n; i++)
            {
                for (int j = i + 1; j < n; j++)
                {
                    float d = MathF.Abs(reference[j].Values[metric] - reference[i].Values[metric]);
                    if (d > Noise(reference, i, j)) scale = MathF.Max(scale, d);
                }
            }
            if (scale <= 0f) return false; // probes do not differ beyond noise: nothing to rank

            for (int i = 0; i < n; i++)
            {
                for (int j = i + 1; j < n; j++)
                {
                    float dRef = reference[j].Values[metric] - reference[i].Values[metric];
                    float dCand = candidate[j].Values[metric] - candidate[i].Values[metric];
                    // Only the scatter of the reference is forgiven: a noisy candidate must not pass more easily.
                    float noise = Noise(reference, i, j);
                    float error = MathF.Max(MathF.Abs(dCand - dRef) - noise, 0f) / scale;
                    maxRank = MathF.Max(maxRank, error);

                    // Only pairs that differ clearly in the reference must keep their order.
                    if (MathF.Abs(dRef) > MathF.Max(noise, maxRankingDeviation * scale) && dRef * dCand <= 0f)
                    {
                        reasons.Add($"{metric}: order of {ProbeName(i)} and {ProbeName(j)} is reversed");
                    }
                    else if (error > maxRankingDeviation)
                    {
                        reasons.Add(
                            $"{metric}: difference {ProbeName(i)} -> {ProbeName(j)} is off by {F(error * 100f)} % of the largest design difference (allowed {F(maxRankingDeviation * 100f)} %)");
                    }
                }
            }
            return true;
        }

        public static string ProbeName(int index) => index == 0 ? "base design" : $"probe {index}";

        private static bool TryGet(CalibrationProbeResult probe, string metric, out float value)
            => probe.Values.TryGetValue(metric, out value) && float.IsFinite(value);

        private static string F(float value) => value.ToString("0.0", CultureInfo.InvariantCulture);
    }

    /// <summary>Deterministic probe designs for the ranking calibration.</summary>
    public static class CalibrationProbeDesigns
    {
        public const float DefaultStep = 0.4f;

        /// <summary>
        /// Base design plus two opposite moves towards the parameter bounds (fraction <paramref name="step"/> of the distance;
        /// neighbouring parameters move in opposite directions so the probes differ in shape, not only in size).
        /// Only the base design when no parameter can move.
        /// </summary>
        public static IReadOnlyList<Dictionary<string, float>> Build(
            IReadOnlyDictionary<string, float> baseParameters,
            IReadOnlyDictionary<string, (float Min, float Max)> bounds,
            float step = DefaultStep)
        {
            ArgumentNullException.ThrowIfNull(baseParameters);
            ArgumentNullException.ThrowIfNull(bounds);

            var designs = new List<Dictionary<string, float>> { new(baseParameters) };
            var movable = baseParameters.Keys
                .Where(k => bounds.TryGetValue(k, out var b) && b.Max > b.Min)
                .OrderBy(k => k, StringComparer.Ordinal)
                .ToList();
            if (movable.Count == 0 || step <= 0f) return designs;

            foreach (int sign in new[] { 1, -1 })
            {
                var design = new Dictionary<string, float>(baseParameters);
                for (int i = 0; i < movable.Count; i++)
                {
                    string key = movable[i];
                    (float min, float max) = bounds[key];
                    bool up = (i % 2 == 0) == (sign > 0);
                    float value = baseParameters[key];
                    float target = up ? max : min;
                    design[key] = Math.Clamp(value + step * (target - value), min, max);
                }
                designs.Add(design);
            }
            return designs;
        }
    }
}
