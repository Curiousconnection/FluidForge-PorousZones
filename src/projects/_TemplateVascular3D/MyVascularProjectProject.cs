using FluidForge.Composition;
using FluidForge.Core;

namespace FluidForge.Projects.MyVascularProject
{
    /// <summary>
    /// Project wiring for a vascular (organic branched channel) OpenFOAM internal-flow project built on
    /// <c>FluidForge.Kernels.Vascular</c>. <c>scripts\new-project.ps1 &lt;Name&gt; -Template Vascular3D</c> copies this folder
    /// and replaces <c>MyVascularProject</c> across filenames, classes, namespaces, and JSON headers.
    /// </summary>
    public sealed class MyVascularProjectProject : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "MyVascularProject";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context)
            => new MyVascularProjectGeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IGeometryConstraintEvaluator? CreateGeometryConstraints(ProjectContext context)
            => new MyVascularProjectGeometryConstraints();

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context)
            => new MyVascularProjectFitnessCalculator(context.Project);
    }
}
