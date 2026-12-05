using System;
using FluidForge.Composition;
using FluidForge.Core;
using FluidForge.Solvers.OpenFoam;

namespace FluidForge.Projects.WtAdapter
{
    /// <summary>
    /// Window-to-heat-exchanger transition of a pendulum ventilator (OpenFOAM internal flow).
    /// The honeycomb heat exchanger is a porous zone (fork extension <c>PorousZones</c>) derived from the honeycomb data
    /// in <c>project.json</c> unless <c>solvers/openfoam.json</c> defines zones itself. See <c>Anforderungen.md</c>.
    /// </summary>
    public sealed class WtAdapterProject : OpenFoamProjectDefinition
    {
        /// <summary>Darcy friction constant f*Re of a hexagonal channel in laminar flow.</summary>
        public const float HexagonFRe = 60.2f;

        public const string ZoneName = "exchanger";

        /// <inheritdoc />
        public override string Name => "WtAdapter";

        /// <summary>The surface is built analytically: no PicoGK runtime needed.</summary>
        public override IGeometryKernel CreateKernel() => new DirectGeometryKernel();

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context)
            => new WtAdapterGeometryGenerator(context.Project);

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context)
            => new WtAdapterFitnessCalculator(context.Project);

        /// <inheritdoc />
        public override SolverStage[] CreateStages(ProjectContext context)
        {
            var options = context.LoadSolverOptions<OpenFoamOptions>("openfoam");
            if (options.PorousZones.Count == 0)
                options.PorousZones.Add(ExchangerZone(context.Project));

            return new[]
            {
                new SolverStage(new OpenFoamSnappyMesher(options), new OpenFoamSimpleSolver(options))
            };
        }

        /// <summary>Porous zone of the heat exchanger: cylinder 0 &lt;= x &lt;= length, axis along x, touching y = 0.</summary>
        public static PorousZoneOptions ExchangerZone(ProjectConfig project)
        {
            WtAdapterDimensions dims = new WtAdapterGeometryGenerator(project).Dimensions;
            float cell = Target(project, "HoneycombCellMm", 3.0f);
            float wallMm = Target(project, "HoneycombWallMm", 0.5f);
            float developing = Target(project, "HoneycombDevelopingFactor", 1.25f);

            return new PorousZoneOptions
            {
                Name = ZoneName,
                Point1Mm = new[] { 0f, dims.ExchangerRadiusMm, 0f },
                Point2Mm = new[] { dims.ExchangerLengthMm, dims.ExchangerRadiusMm, 0f },
                RadiusMm = dims.ExchangerRadiusMm + 1f,
                DarcyAxial = HoneycombDarcy(cell, wallMm, developing)
            };
        }

        /// <summary>
        /// Darcy coefficient (1/m², superficial velocity) of straight hexagonal channels:
        /// d = (f Re) / (2 * porosity * D_h²) * developing-flow factor, porosity = (cell / (cell + wall))², D_h = cell.
        /// </summary>
        public static float HoneycombDarcy(float cellMm, float wallMm, float developingFactor)
        {
            double dh = cellMm * 1e-3;
            double porosity = Math.Pow(cellMm / (cellMm + wallMm), 2);
            return (float)(HexagonFRe / (2.0 * porosity * dh * dh) * developingFactor);
        }

        private static float Target(ProjectConfig project, string key, float fallback)
        {
            if (!project.OptimizationTargets.TryGetValue(key, out float v)) return fallback;
            if (!float.IsFinite(v) || v <= 0f)
            {
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} WtAdapter OptimizationTargets.{key} must be finite and > 0 (got {v}).");
            }
            return v;
        }
    }
}
