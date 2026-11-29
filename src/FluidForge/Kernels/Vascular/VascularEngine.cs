using System;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// End-to-end pure-C# facade composing the full 3D vascular synthesis pipeline:
    /// Geodesic SDF Field (V.1) -&gt; Topology Synthesizer (V.2) -&gt; 1D Hydraulic Pre-Balancing (V.4)
    /// -&gt; Variational Elastic-Spline Optimizer (V.3) -&gt; Quality Gate Evaluation &amp; 1D Hydraulics.
    /// </summary>
    public static class VascularEngine
    {
        /// <summary>
        /// Synthesizes, pre-balances, optimizes, and evaluates a complete 3D vascular network
        /// for any domain-agnostic <see cref="VascularProblemSpec"/>.
        /// </summary>
        public static VascularNetwork Build(
            VascularProblemSpec problem,
            VascularSynthesisOptions? options = null,
            IVascularTopologySynthesizer? synthesizer = null,
            VascularFluidProperties? fluid = null)
        {
            ArgumentNullException.ThrowIfNull(problem);
            VascularSynthesisOptions opt = options ?? VascularSynthesisOptions.Default;

            var field = new VascularGeodesicField(problem);
            IVascularTopologySynthesizer synth = synthesizer ?? new GeodesicBotTopologySynthesizer();
            VascularTopologyGraph topo = synth.Synthesize(problem, opt, field);
            VascularTopologyGraph preBalanced = VascularHydraulics1D.ApplyPreBalancing(topo, problem, opt, fluid);
            VascularTopologyGraph optimized = VariationalSplineOptimizer.Optimize(preBalanced, problem, opt);
            VascularQualityReport quality = VascularQualityEvaluator.Evaluate(optimized, problem);
            VascularHydraulicResult hyd = VascularHydraulics1D.Evaluate(optimized, problem, fluid);

            return new VascularNetwork(
                optimized, quality, hyd.TotalPressureDropPa, hyd.FlowImbalanceCv,
                VascularChannelReynolds.From(hyd, fluid ?? VascularFluidProperties.WaterDefault));
        }
    }
}
