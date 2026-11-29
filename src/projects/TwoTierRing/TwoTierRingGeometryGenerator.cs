using System;
using System.Collections.Generic;
using System.IO;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.TwoTierRing
{
    /// <summary>
    /// Geometry generator of <c>TwoTierRing</c>: synthesizes the vascular network for the DNA parameters
    /// (<see cref="VascularEngine"/>), exports the multi-patch CFD fluid domain (<c>inlet</c>, <c>outlet_NN</c>, <c>wall</c>)
    /// and, for feasible designs and <c>ExportPrintableSolid</c> = 1, the complete printable part
    /// (<see cref="TwoTierRingSolidBuilder"/>). Hard gates are reported as normalized margins
    /// (<c>Gate_&lt;Name&gt;</c>, &gt;= 0 passes) for <see cref="TwoTierRingGeometryConstraints"/>; the 1D hydraulic
    /// prediction is reported as <c>PredictedPressureDropPa</c> / <c>PredictedFlowImbalanceCv</c>.
    /// </summary>
    public sealed class TwoTierRingGeometryGenerator : IGeometryGenerator
    {
        private readonly ProjectConfig? _project;
        private readonly bool _exportShell;

        public TwoTierRingGeometryGenerator(ProjectConfig? project = null)
        {
            _project = project;
            _exportShell = project?.OptimizationTargets != null
                && project.OptimizationTargets.TryGetValue("ExportPrintableSolid", out float v) && v > 0.5f;
        }

        /// <inheritdoc />
        public GeometryResult GenerateAndExport(
            int iteration,
            int variant,
            Dictionary<string, float> parameters,
            string outputDirectory,
            SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            ArgumentException.ThrowIfNullOrWhiteSpace(outputDirectory);
            Directory.CreateDirectory(outputDirectory);

            VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(_project);
            VascularNetwork net = VascularEngine.Build(spec, TwoTierRingProblem.ToOptions(parameters, _project), null, TwoTierRingProblem.Fluid);
            string baseName = $"Model_Gen{iteration}_Var{variant}";

            GeometryResult result;
            try
            {
                result = VascularFluidDomainExporter.Export(net.Graph, spec, outputDirectory, baseName).ToGeometryResult();
            }
            catch (InvalidOperationException) when (!net.Quality.IsFeasible)
            {
                // An infeasible design never reaches meshing (its hard gates are pre-solve constraints); a degenerate fluid
                // (e.g. self-intersecting, not watertight) must not abort the optimization run, so it is reported without STL.
                result = new GeometryResult();
            }

            float solidVolume = 0f;
            if (_exportShell && net.Quality.IsFeasible)
                solidVolume = TwoTierRingSolidBuilder.BuildAndExport(net.Graph, spec, TwoTierRingProblem.LayoutFor(_project), Path.Combine(outputDirectory, $"{baseName}_printable.stl"));

            foreach (VascularGateResult gate in net.Quality.Gates)
                result.AddMetric(GateMetricName(gate.Name), gate.NormalizedMargin, MetricScaling.None);
            result.AddMetric("GeometryFeasible", net.Quality.IsFeasible ? 1f : 0f, MetricScaling.None);
            result.AddMetric("PredictedPressureDropPa", net.PredictedPressureDropPa, MetricScaling.None);
            result.AddMetric("PredictedFlowImbalanceCv", net.PredictedFlowImbalanceCv, MetricScaling.None);
            result.AddMetric("TotalLengthMm", net.Quality.TotalLengthMm, MetricScaling.Linear);
            result.AddMetric("MinBendRadiusRatio", net.Quality.MinBendRadiusRatio, MetricScaling.None);
            result.AddMetric("MaxBifurcationAngleDeg", net.Quality.MaxBifurcationAngleDeg, MetricScaling.None);
            result.AddMetric("MinUnbundledGapMm", net.Quality.MinUnbundledGapMm, MetricScaling.Linear);
            result.AddMetric("PrintableSolidVolume", solidVolume, MetricScaling.Volume);
            result.AddChannelReynolds(net.ChannelReynolds);
            return result;
        }

        /// <summary>Metric name of a hard gate margin.</summary>
        public static string GateMetricName(string gateName) => "Gate_" + gateName;
    }
}
