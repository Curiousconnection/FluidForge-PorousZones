using System;
using System.Collections.Generic;
using System.IO;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.PlateSpreader1to16
{
    /// <summary>
    /// Geometry generator of <c>PlateSpreader1to16</c>: synthesizes the vascular network for the DNA parameters
    /// (<see cref="VascularEngine"/>), exports the multi-patch CFD fluid domain (<c>inlet</c>, <c>outlet_NN</c>, <c>wall</c>)
    /// and, for feasible designs, the printable wall shell. Hard gates are reported as normalized margins
    /// (<c>Gate_&lt;Name&gt;</c>, &gt;= 0 passes) for <see cref="PlateSpreader1to16GeometryConstraints"/>; the 1D hydraulic
    /// prediction is reported as <c>PredictedPressureDropPa</c> / <c>PredictedFlowImbalanceCv</c>. No project-specific
    /// code is needed here: edit <see cref="PlateSpreader1to16Problem"/> instead.
    /// </summary>
    public sealed class PlateSpreader1to16GeometryGenerator : IGeometryGenerator
    {
        private readonly ProjectConfig? _project;
        private readonly bool _exportShell;

        public PlateSpreader1to16GeometryGenerator(ProjectConfig? project = null)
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

            VascularProblemSpec spec = PlateSpreader1to16Problem.BuildSpec(_project);
            VascularNetwork net = VascularEngine.Build(spec, PlateSpreader1to16Problem.ToOptions(parameters, _project));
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
                solidVolume = VascularFluidDomainExporter.ExportShell(net.Graph, spec, Path.Combine(outputDirectory, $"{baseName}_printable.stl"));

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
