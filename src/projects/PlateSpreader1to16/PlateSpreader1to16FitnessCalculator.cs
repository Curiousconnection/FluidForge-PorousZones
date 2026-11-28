using System;
using System.Collections.Generic;
using FluidForge.Core;

namespace FluidForge.Projects.PlateSpreader1to16
{
    /// <summary>
    /// Two-objective fitness of <c>PlateSpreader1to16</c>: minimize the CFD pressure drop (<c>PressureDrop</c>, mass-flux
    /// weighted total pressure) and the outlet flow imbalance (<c>FlowImbalance</c>) with BoTorch qNEHVI; a guarded scalar
    /// fallback serves the built-in optimizers.
    /// </summary>
    public sealed class PlateSpreader1to16FitnessCalculator : ObjectiveEvaluatorBase
    {
        private static readonly string[] RequiredMetricNames = { "PressureDrop", "FlowImbalance" };
        private static readonly string[] ComparisonMetricNames =
            { "PressureDrop", "FlowImbalance", "MassBalanceError", "Volume", "PredictedPressureDropPa", "PredictedFlowImbalanceCv" };

        public PlateSpreader1to16FitnessCalculator(ProjectConfig project)
        {
            ArgumentNullException.ThrowIfNull(project);
        }

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RequiredMetrics => RequiredMetricNames;

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RawComparisonMetrics => ComparisonMetricNames;

        /// <inheritdoc />
        public override EvaluationOutcome EvaluateObjectives(ModelRecord record, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(record);
            if (!record.PassiveParameters.TryGetValue("PressureDrop", out float dp) ||
                !record.PassiveParameters.TryGetValue("FlowImbalance", out float imbalance) ||
                !float.IsFinite(dp) || !float.IsFinite(imbalance))
            {
                return new EvaluationOutcome { ScalarFitnessOverride = DefaultFailedFitness };
            }

            return new EvaluationOutcome
            {
                Objectives =
                {
                    new ObjectiveValue("PressureDrop", dp, OptimizationDirection.Minimize, 0.5f),
                    new ObjectiveValue("FlowImbalance", imbalance, OptimizationDirection.Minimize, 0.5f)
                },
                ScalarFitnessOverride = 1000.0f / (MathF.Max(1.0f, dp) + 100.0f * (1.0f + MathF.Max(0.0f, imbalance)))
            };
        }
    }
}
