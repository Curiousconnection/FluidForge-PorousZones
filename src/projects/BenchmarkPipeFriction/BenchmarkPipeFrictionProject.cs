using FluidForge.Composition;
using FluidForge.Core;

namespace FluidForge.Projects.BenchmarkPipeFriction
{
    /// <summary>
    /// Straight smooth pipe literature benchmark (<c>Internal3D</c> / OpenFOAM, Re_D ~ 1e5) against the Princeton
    /// Superpipe friction factor.
    /// </summary>
    public sealed class BenchmarkPipeFrictionProject : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "BenchmarkPipeFriction";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context)
            => new BenchmarkPipeFrictionGeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context)
            => new BenchmarkPipeFrictionFitnessCalculator(context.Project);
    }
}
