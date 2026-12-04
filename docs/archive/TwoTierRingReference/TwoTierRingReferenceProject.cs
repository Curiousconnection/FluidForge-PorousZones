using System;
using System.Collections.Generic;
using System.IO;
using FluidForge.Composition;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using FluidForge.Kernels.Vascular;
using FluidForge.Projects.TwoTierRing;

namespace FluidForge.Projects.TwoTierRingReference
{
    /// <summary>Single-run comparison part of <c>TwoTierRing</c> (ring main with constant branches), same evaluation.</summary>
    public sealed class TwoTierRingReferenceProject : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "TwoTierRingReference";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context) => new TwoTierRingReferenceGeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context) => new TwoTierRingFitnessCalculator(context.Project);
    }

    /// <summary>Exports the ring main as multi-patch fluid domain; DNA <c>RingRadiusMm</c> (ring main channel radius).</summary>
    public sealed class TwoTierRingReferenceGeometryGenerator : IGeometryGenerator
    {
        private readonly ProjectConfig? _project;

        public TwoTierRingReferenceGeometryGenerator(ProjectConfig? project = null) => _project = project;

        /// <inheritdoc />
        public GeometryResult GenerateAndExport(int iteration, int variant, Dictionary<string, float> parameters, string outputDirectory, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            ArgumentException.ThrowIfNullOrWhiteSpace(outputDirectory);
            Directory.CreateDirectory(outputDirectory);

            VascularProblemSpec spec = TwoTierRingProblem.BuildSpec(_project);
            float ringRadius = parameters.TryGetValue("RingRadiusMm", out float r) ? r : 6.5f;
            VascularTopologyGraph graph = TwoTierRingReferenceGraph.Build(spec, TwoTierRingProblem.LayoutFor(_project), ringRadius: ringRadius);
            VascularHydraulicResult hyd = VascularHydraulics1D.Evaluate(graph, spec, TwoTierRingProblem.Fluid);

            GeometryResult result = VascularFluidDomainExporter.Export(graph, spec, outputDirectory, $"Model_Gen{iteration}_Var{variant}").ToGeometryResult();
            result.AddMetric("PredictedPressureDropPa", hyd.TotalPressureDropPa, MetricScaling.None);
            result.AddMetric("PredictedFlowImbalanceCv", hyd.FlowImbalanceCv, MetricScaling.None);
            result.AddChannelReynolds(VascularChannelReynolds.From(hyd, TwoTierRingProblem.Fluid));
            return result;
        }
    }
}
