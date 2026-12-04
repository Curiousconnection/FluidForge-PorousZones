using System;
using System.Collections.Generic;
using FluidForge.Core;

namespace FluidForge.Projects.BenchmarkPipeFriction
{
    /// <summary>
    /// Records the literature friction factor (Princeton Superpipe fit, McKeon et al. 2004) and the total loss coefficient.
    /// The developed friction factor follows from two runs of different length:
    /// <c>lambda = (zeta_long - zeta_short) / (L_long/D - L_short/D)</c> (identical entrance region cancels).
    /// </summary>
    public sealed class BenchmarkPipeFrictionFitnessCalculator : ObjectiveEvaluatorBase
    {
        private static readonly string[] RequiredMetricNames = { "PressureDrop" };
        private static readonly string[] ComparisonMetricNames =
            { "PressureDrop", "TotalLossCoeff_Zeta", "FrictionFactor_Superpipe" };

        private readonly float _radiusMm;
        private readonly float _density;
        private readonly float _viscosity;
        private readonly float _velocity;

        public BenchmarkPipeFrictionFitnessCalculator(ProjectConfig? project = null)
        {
            _radiusMm = Read(project, "PipeRadiusMm", BenchmarkPipeFrictionGeometryGenerator.DefaultPipeRadiusMm);
            _density = Read(project, "ReferenceDensity", 998.2f);
            _viscosity = Read(project, "ReferenceViscosity", 0.001002f);
            _velocity = Read(project, "ReferenceInletVelocity", 3.34f);
        }

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RequiredMetrics => RequiredMetricNames;

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RawComparisonMetrics => ComparisonMetricNames;

        /// <summary>Superpipe friction factor: <c>1/sqrt(lambda) = 1.930 log10(Re sqrt(lambda)) - 0.537</c>.</summary>
        public static double SuperpipeFrictionFactor(double reynolds)
        {
            double lambda = 0.02;
            for (int i = 0; i < 100; i++)
            {
                double x = 1.930 * Math.Log10(reynolds * Math.Sqrt(lambda)) - 0.537;
                lambda = 1.0 / (x * x);
            }
            return lambda;
        }

        /// <inheritdoc />
        public override EvaluationOutcome EvaluateObjectives(ModelRecord record, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(record);

            if (!record.PassiveParameters.TryGetValue("PressureDrop", out float pressureDrop) || !float.IsFinite(pressureDrop))
                return new EvaluationOutcome { ScalarFitnessOverride = DefaultFailedFitness };

            double q = 0.5 * _density * _velocity * _velocity;
            double reynolds = _density * _velocity * 2.0 * _radiusMm * 0.001 / Math.Max(_viscosity, 1e-12);
            record.PassiveParameters["TotalLossCoeff_Zeta"] = (float)(pressureDrop / Math.Max(q, 1e-12));
            record.PassiveParameters["FrictionFactor_Superpipe"] = (float)SuperpipeFrictionFactor(reynolds);

            return new EvaluationOutcome
            {
                Objectives = { new ObjectiveValue("PressureDrop", pressureDrop, OptimizationDirection.Minimize) }
            };
        }

        private static float Read(ProjectConfig? project, string key, float fallback)
            => project?.OptimizationTargets != null && project.OptimizationTargets.TryGetValue(key, out float v)
               && float.IsFinite(v) && v > 0f ? v : fallback;
    }
}
