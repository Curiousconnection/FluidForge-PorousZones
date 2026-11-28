using FluidForge.Composition;
using FluidForge.Core;

namespace FluidForge.Projects.PlateSpreader1to16
{
    /// <summary>
    /// Project wiring for a vascular (organic branched channel) OpenFOAM internal-flow project built on
    /// <c>FluidForge.Kernels.Vascular</c>. <c>scripts\new-project.ps1 &lt;Name&gt; -Template Vascular3D</c> copies this folder
    /// and replaces <c>PlateSpreader1to16</c> across filenames, classes, namespaces, and JSON headers.
    /// </summary>
    public sealed class PlateSpreader1to16Project : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "PlateSpreader1to16";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context)
            => new PlateSpreader1to16GeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IGeometryConstraintEvaluator? CreateGeometryConstraints(ProjectContext context)
            => new PlateSpreader1to16GeometryConstraints();

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context)
            => new PlateSpreader1to16FitnessCalculator(context.Project);
    }
}
