using System;
using System.Collections.Generic;
using System.Linq;
using FluidForge.Core;

namespace FluidForge.Projects.WtAdapter
{
    /// <summary>
    /// Two objectives for the transition: flow maldistribution over the heat exchanger face as coefficient of variation
    /// of the 19 field flows (<c>FlowCv</c>, minimize; the heat recovery loss of a regenerator grows roughly with the
    /// variance, so a single strong outlier counts more than a broad small scatter) and total pressure drop
    /// inlet -> behind the honeycomb (<c>PressureDrop</c>, minimize). The uniformity index <c>Uniformity</c> (mean
    /// absolute deviation) is still reported. Hard limit:
    /// <c>OptimizationTargets.MaxPressureDropPa</c>. Fork project, see <c>Anforderungen.md</c>.
    /// </summary>
    /// <remarks>
    /// Uniformity index (Weltens et al. 1993) for equal-area fields:
    /// <c>gamma = 1 - 1/(2n) * sum |q_i / q_mean - 1|</c>, 1 = perfectly uniform.
    /// </remarks>
    public sealed class WtAdapterFitnessCalculator : ObjectiveEvaluatorBase
    {
        public const string UniformityKey = "Uniformity";
        public const string CvKey = "FlowCv";

        private static readonly string[] ShareKeys = Enumerable.Range(1, WtAdapterSurface.OutletCount)
            .Select(i => $"FlowShare_{WtAdapterSurface.OutletPatch(i)}")
            .ToArray();

        private static readonly string[] RequiredMetricNames = new[] { "PressureDrop" }.Concat(ShareKeys).ToArray();

        private static readonly string[] ComparisonMetricNames =
            { "PressureDrop", "FlowImbalance", "MassBalanceError", "AdapterWallArea", "AdapterLengthMm" };

        private readonly float _maxPressureDropPa;

        public WtAdapterFitnessCalculator(ProjectConfig project)
        {
            ArgumentNullException.ThrowIfNull(project);
            if (!project.OptimizationTargets.TryGetValue("MaxPressureDropPa", out _maxPressureDropPa) ||
                !float.IsFinite(_maxPressureDropPa) || _maxPressureDropPa <= 0f)
            {
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} WtAdapter needs OptimizationTargets.MaxPressureDropPa > 0 in project.json.");
            }
        }

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RequiredMetrics => RequiredMetricNames;

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RawComparisonMetrics => ComparisonMetricNames;

        /// <summary>Uniformity index from flow shares of equal-area fields (any unit, e.g. percent).</summary>
        public static float UniformityIndex(IReadOnlyList<float> shares)
        {
            ArgumentNullException.ThrowIfNull(shares);
            if (shares.Count == 0) return float.NaN;
            double mean = shares.Average(s => (double)s);
            if (!(Math.Abs(mean) > 1e-12)) return float.NaN;
            double dev = shares.Sum(s => Math.Abs(s / mean - 1.0));
            return (float)(1.0 - dev / (2.0 * shares.Count));
        }

        /// <summary>Coefficient of variation (population standard deviation / mean) of equal-area field flows.</summary>
        public static float CoefficientOfVariation(IReadOnlyList<float> shares)
        {
            ArgumentNullException.ThrowIfNull(shares);
            if (shares.Count == 0) return float.NaN;
            double mean = shares.Average(s => (double)s);
            if (!(Math.Abs(mean) > 1e-12)) return float.NaN;
            double var = shares.Sum(s => (s - mean) * (s - mean)) / shares.Count;
            return (float)(Math.Sqrt(var) / mean);
        }

        /// <inheritdoc />
        public override EvaluationOutcome EvaluateObjectives(ModelRecord record, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(record);

            var shares = new List<float>(ShareKeys.Length);
            foreach (string key in ShareKeys)
            {
                if (!record.PassiveParameters.TryGetValue(key, out float s) || !float.IsFinite(s))
                    return new EvaluationOutcome { ScalarFitnessOverride = DefaultFailedFitness };
                shares.Add(s);
            }

            if (!record.PassiveParameters.TryGetValue("PressureDrop", out float dp) || !float.IsFinite(dp))
                return new EvaluationOutcome { ScalarFitnessOverride = DefaultFailedFitness };

            float gamma = UniformityIndex(shares);
            if (!float.IsFinite(gamma))
                return new EvaluationOutcome { ScalarFitnessOverride = DefaultFailedFitness };

            record.PassiveParameters[UniformityKey] = gamma;
            float cv = CoefficientOfVariation(shares);
            record.PassiveParameters[CvKey] = cv;

            float margin = (_maxPressureDropPa - dp) / _maxPressureDropPa;
            return new EvaluationOutcome
            {
                Objectives =
                {
                    new ObjectiveValue(CvKey, cv, OptimizationDirection.Minimize, 0.5f),
                    new ObjectiveValue("PressureDrop", dp, OptimizationDirection.Minimize, 0.5f)
                },
                Constraints =
                {
                    new ConstraintEvaluation("MaxPressureDropPa", dp, _maxPressureDropPa, margin >= 0f, margin)
                },
                // Scalar ranking for logs and single-objective fallbacks: uniformity, damped by pressure drop.
                ScalarFitnessOverride = 100f * (1f - cv) / (1f + MathF.Max(0f, dp) / _maxPressureDropPa)
            };
        }
    }
}
