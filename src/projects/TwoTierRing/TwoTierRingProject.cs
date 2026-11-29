using FluidForge.Composition;
using FluidForge.Core;

namespace FluidForge.Projects.TwoTierRing
{
    /// <summary>
    /// Project wiring for a vascular (organic branched channel) OpenFOAM internal-flow project built on
    /// <c>FluidForge.Kernels.Vascular</c>. <c>scripts\new-project.ps1 &lt;Name&gt; -Template Vascular3D</c> copies this folder
    /// and replaces <c>TwoTierRing</c> across filenames, classes, namespaces, and JSON headers.
    /// </summary>
    public sealed class TwoTierRingProject : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "TwoTierRing";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context)
            => new TwoTierRingGeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IGeometryConstraintEvaluator? CreateGeometryConstraints(ProjectContext context)
            => new TwoTierRingGeometryConstraints();

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context)
            => new TwoTierRingFitnessCalculator(context.Project);
    }
}
