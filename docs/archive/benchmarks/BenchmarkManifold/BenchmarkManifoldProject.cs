using System;
using System.Collections.Generic;
using FluidForge.Composition;
using FluidForge.Core;

namespace FluidForge.Projects.BenchmarkManifold
{
    /// <summary>
    /// Dividing-flow manifold literature benchmark (<c>Internal3D</c> / OpenFOAM, air, Re 13,200 to 39,200) against the
    /// measured flow shares of Tomor and Kristof 2016, DOI 10.3311/PPme.8518.
    /// </summary>
    public sealed class BenchmarkManifoldProject : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "BenchmarkManifold";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context) => new BenchmarkManifoldGeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context) => new BenchmarkManifoldFitnessCalculator();
    }

    /// <summary>Single-run evaluation; the flow shares <c>FlowShare_outlet_NN</c> (percent) are the benchmark result.</summary>
    public sealed class BenchmarkManifoldFitnessCalculator : ObjectiveEvaluatorBase
    {
        private static readonly string[] RequiredMetricNames = { "PressureDrop" };
        private static readonly string[] ComparisonMetricNames = { "PressureDrop", "FlowImbalance" };

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RequiredMetrics => RequiredMetricNames;

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RawComparisonMetrics => ComparisonMetricNames;

        /// <inheritdoc />
        public override EvaluationOutcome EvaluateObjectives(ModelRecord record, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(record);
            if (!record.PassiveParameters.TryGetValue("PressureDrop", out float dp) || !float.IsFinite(dp))
                return new EvaluationOutcome { ScalarFitnessOverride = DefaultFailedFitness };
            return new EvaluationOutcome { Objectives = { new ObjectiveValue("PressureDrop", dp, OptimizationDirection.Minimize) } };
        }
    }
}
