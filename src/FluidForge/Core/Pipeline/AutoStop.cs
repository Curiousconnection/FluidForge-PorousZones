using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace FluidForge.Core
{
    /// <summary>Result of an automatic stop check.</summary>
    /// <param name="Stop">Whether the run should terminate after this iteration.</param>
    /// <param name="Improvement">Measured relative improvement over the window; <c>null</c> if not yet determinable.</param>
    /// <param name="Message">Human-readable message for the log.</param>
    public sealed record AutoStopDecision(bool Stop, double? Improvement, string Message);

    /// <summary>
    /// Decides whether optimization should stop automatically (<see cref="AutoStopConfig"/>).
    /// Pure function over the history so it can be unit-tested without the pipeline and stops at the
    /// exact same point on resume (same history from the journal).
    ///
    /// <para>
    /// Only completed, non-disqualified, feasible variants count toward the initialization phase and
    /// <c>WindowVariants</c>. For single-objective runs, relative improvement of best scalar fitness
    /// is measured. For 2-objective runs, relative improvement of 2D Pareto hypervolume against a
    /// deterministic reference point anchored to the initial prefix is measured. For 3+ objectives,
    /// scalar fitness is used as fallback with an explanatory note.
    /// </para>
    /// </summary>
    public static class AutoStop
    {
        /// <summary>Below this magnitude, the reference value is treated as 0 and relative improvement cannot be computed.</summary>
        private const double ZeroThreshold = 1e-9;

        /// <summary>
        /// Checks whether automatic stopping is enabled. Validates all settings upfront and fails
        /// with a configuration error before the first evaluation rather than after hours of runtime.
        /// </summary>
        public static bool IsEnabled(AutoStopConfig? config)
        {
            if (config == null) return false;

            bool enabled;
            switch ((config.Mode ?? "Off").Trim().ToLowerInvariant())
            {
                case "on": enabled = true; break;
                case "off": enabled = false; break;
                default:
                    throw new InvalidOperationException(
                        $"{OutputConventions.ConfigTag} AutoStop.Mode = \"{config.Mode}\" is unknown. Allowed values: \"On\" or \"Off\".");
            }

            if (!enabled) return false;

            if (float.IsNaN(config.MinImprovement) || config.MinImprovement < 0f)
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} AutoStop.MinImprovement must not be negative (0.01 = 1 %).");
            if (config.WindowVariants < 1)
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} AutoStop.WindowVariants must be at least 1.");
            if (config.MinInitialVariants < 0)
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} AutoStop.MinInitialVariants must not be negative.");

            return true;
        }

        /// <summary>
        /// Evaluates whether the run should stop given the current optimization history.
        /// </summary>
        /// <param name="history">Evaluation history in chronological order.</param>
        /// <param name="config">AutoStop configuration.</param>
        /// <param name="objectives">
        /// Optional objective specifications. When <c>null</c> or empty, objectives are inferred from
        /// the first valid feasible record carrying <see cref="ModelRecord.Objectives"/>.
        /// </param>
        /// <param name="minInitialValidVariants">
        /// Fallback minimum number of valid feasible variants before the measurement window begins
        /// when <see cref="AutoStopConfig.MinInitialVariants"/> is <c>0</c>.
        /// </param>
        public static AutoStopDecision Evaluate(
            IReadOnlyList<ModelRecord> history,
            AutoStopConfig config,
            IReadOnlyList<ExternalObjectiveSpec>? objectives = null,
            int minInitialValidVariants = 0)
        {
            int window = Math.Max(1, config.WindowVariants);
            int effectiveMinInit = config.MinInitialVariants > 0
                ? config.MinInitialVariants
                : Math.Max(0, minInitialValidVariants);
            int requiredBefore = Math.Max(1, effectiveMinInit);
            int minValidRequired = requiredBefore + window;
            string threshold = Percent(config.MinImprovement);

            var validHistory = new List<ModelRecord>(history.Count);
            for (int i = 0; i < history.Count; i++)
            {
                ModelRecord record = history[i];
                if (IsValidFeasible(record))
                    validHistory.Add(record);
            }

            List<(string Name, OptimizationDirection Direction)> objSpecs = ResolveObjectiveSpecs(validHistory, objectives);

            if (objSpecs.Count == 2)
            {
                return EvaluateHypervolume2D(validHistory, objSpecs, config, window, effectiveMinInit, requiredBefore, minValidRequired, threshold);
            }

            if (validHistory.Count < minValidRequired)
            {
                return new AutoStopDecision(false, null,
                    $"too few valid variants yet ({validHistory.Count}, measurement starts at {minValidRequired}).");
            }

            int splitIndex = validHistory.Count - window;
            double? before = BestFitness(validHistory, 0, splitIndex);
            double? now = BestFitness(validHistory, 0, validHistory.Count);

            if (before == null || now == null)
                return new AutoStopDecision(false, null,
                    "no valid variant before the measurement window yet.");

            if (Math.Abs(before.Value) < ZeroThreshold)
                return new AutoStopDecision(false, null,
                    "best fitness before the measurement window is 0; percentage improvement cannot be determined.");

            double improvement = (now.Value - before.Value) / Math.Abs(before.Value);
            string fallbackNote = objSpecs.Count >= 3
                ? $" (note: {objSpecs.Count} objectives detected; hypervolume AutoStop currently supports 2 objectives, falling back to scalar fitness)"
                : "";
            string measured = $"Best fitness improvement over the last {window} valid variants: {Percent(improvement)} (threshold {threshold}){fallbackNote}";

            return improvement < config.MinImprovement
                ? new AutoStopDecision(true, improvement, measured + " - stopping optimization.")
                : new AutoStopDecision(false, improvement, measured + " - continuing.");
        }

        private static AutoStopDecision EvaluateHypervolume2D(
            List<ModelRecord> validHistory,
            List<(string Name, OptimizationDirection Direction)> objSpecs,
            AutoStopConfig config,
            int window,
            int effectiveMinInit,
            int requiredBefore,
            int minValidRequired,
            string threshold)
        {
            var points = new List<(double F1, double F2)>(validHistory.Count);
            double sign1 = objSpecs[0].Direction == OptimizationDirection.Maximize ? -1.0 : 1.0;
            double sign2 = objSpecs[1].Direction == OptimizationDirection.Maximize ? -1.0 : 1.0;

            for (int i = 0; i < validHistory.Count; i++)
            {
                ModelRecord r = validHistory[i];
                if (!TryExtractObjectiveValue(r, objSpecs[0].Name, out double v1)
                    || !TryExtractObjectiveValue(r, objSpecs[1].Name, out double v2))
                {
                    continue;
                }

                points.Add((sign1 * v1, sign2 * v2));
            }

            if (points.Count < minValidRequired)
            {
                return new AutoStopDecision(false, null,
                    $"too few valid 2-objective variants yet ({points.Count}, measurement starts at {minValidRequired}).");
            }

            int splitIndex = points.Count - window;
            if (splitIndex < requiredBefore)
            {
                return new AutoStopDecision(false, null,
                    $"too few valid 2-objective variants yet ({points.Count}, measurement starts at {minValidRequired}).");
            }

            int anchorCount = Math.Max(1, effectiveMinInit > 0 ? effectiveMinInit : Math.Min(window, points.Count));
            double minInit1 = points[0].F1;
            double maxInit1 = points[0].F1;
            double minInit2 = points[0].F2;
            double maxInit2 = points[0].F2;

            for (int i = 1; i < anchorCount; i++)
            {
                var p = points[i];
                if (p.F1 < minInit1) minInit1 = p.F1;
                if (p.F1 > maxInit1) maxInit1 = p.F1;
                if (p.F2 < minInit2) minInit2 = p.F2;
                if (p.F2 > maxInit2) maxInit2 = p.F2;
            }

            double r1 = maxInit1 + 0.10 * Math.Max(maxInit1 - minInit1, Math.Abs(maxInit1)) + 1e-6;
            double r2 = maxInit2 + 0.10 * Math.Max(maxInit2 - minInit2, Math.Abs(maxInit2)) + 1e-6;
            var referencePoint = (r1, r2);

            List<(double F1, double F2)> frontBefore = points.GetRange(0, splitIndex);
            double hvBefore = ParetoFrontCalculator.ComputeHypervolume2D(frontBefore, referencePoint);
            double hvNow = ParetoFrontCalculator.ComputeHypervolume2D(points, referencePoint);

            if (hvBefore < ZeroThreshold)
            {
                return new AutoStopDecision(false, null,
                    "2D hypervolume before the measurement window is 0; relative improvement cannot be determined.");
            }

            double improvement = (hvNow - hvBefore) / hvBefore;
            string measured = $"2D hypervolume improvement over the last {window} valid variants: {Percent(improvement)} (threshold {threshold})";

            return improvement < config.MinImprovement
                ? new AutoStopDecision(true, improvement, measured + " - stopping optimization.")
                : new AutoStopDecision(false, improvement, measured + " - continuing.");
        }

        private static bool IsValidFeasible(ModelRecord? record)
            => record != null && !record.SimulationFailed && !record.Disqualified && record.Feasible;

        private static List<(string Name, OptimizationDirection Direction)> ResolveObjectiveSpecs(
            List<ModelRecord> validHistory,
            IReadOnlyList<ExternalObjectiveSpec>? objectives)
        {
            var specs = new List<(string Name, OptimizationDirection Direction)>();
            if (objectives != null && objectives.Count > 0)
            {
                foreach (ExternalObjectiveSpec spec in objectives)
                {
                    if (string.IsNullOrWhiteSpace(spec.Name)) continue;
                    OptimizationDirection dir = string.Equals(spec.Direction, nameof(OptimizationDirection.Maximize), StringComparison.OrdinalIgnoreCase)
                        ? OptimizationDirection.Maximize
                        : OptimizationDirection.Minimize;
                    specs.Add((spec.Name, dir));
                }
                return specs;
            }

            foreach (ModelRecord r in validHistory)
            {
                if (r.Objectives.Count > 0)
                {
                    foreach (ObjectiveValue o in r.Objectives)
                    {
                        specs.Add((o.Name, o.Direction));
                    }
                    break;
                }
            }

            return specs;
        }

        private static bool TryExtractObjectiveValue(ModelRecord record, string name, out double value)
        {
            ObjectiveValue? obj = record.Objectives.FirstOrDefault(
                o => string.Equals(o.Name, name, StringComparison.Ordinal));
            if (obj != null && float.IsFinite(obj.Value))
            {
                value = obj.Value;
                return true;
            }

            if (record.PassiveParameters.TryGetValue(name, out float passive) && float.IsFinite(passive))
            {
                value = passive;
                return true;
            }

            if (record.ActiveParameters.TryGetValue(name, out float active) && float.IsFinite(active))
            {
                value = active;
                return true;
            }

            value = 0.0;
            return false;
        }

        private static double? BestFitness(IReadOnlyList<ModelRecord> validHistory, int from, int to)
        {
            double? best = null;
            for (int i = from; i < to; i++)
            {
                ModelRecord record = validHistory[i];
                if (!float.IsFinite(record.Fitness)) continue;
                if (best == null || record.Fitness > best.Value) best = record.Fitness;
            }
            return best;
        }

        private static string Percent(double fraction)
            => (fraction * 100.0).ToString("0.##", CultureInfo.InvariantCulture) + " %";
    }
}
