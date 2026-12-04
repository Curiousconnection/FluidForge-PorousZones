using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using FluidForge.Composition;
using FluidForge.Core;

namespace FluidForge.Projects.BenchmarkBackstep
{
    /// <summary>
    /// Held-out literature case: backward-facing step of Driver and Seegmiller (NASA TMR 2DBFS), Re_H = 36,000, expected
    /// reattachment length 6.26 +- 0.10 step heights. Slice one step height wide with frictionless side planes.
    /// </summary>
    public sealed class BenchmarkBackstepProject : OpenFoamProjectDefinition
    {
        /// <inheritdoc />
        public override string Name => "BenchmarkBackstep";

        /// <inheritdoc />
        public override IGeometryGenerator CreateGeometry(ProjectContext context) => new BenchmarkBackstepGeometryGenerator();

        /// <inheritdoc />
        public override IFitnessCalculator CreateFitness(ProjectContext context) => new BenchmarkBackstepFitnessCalculator();
    }

    /// <summary>Prismatic channel: 8 H high and 110 H long upstream, 9 H high and 50 H long downstream, step at x = 0.</summary>
    public sealed class BenchmarkBackstepGeometryGenerator : IGeometryGenerator
    {
        public const float StepMm = 12.7f, UpstreamSteps = 110f, DownstreamSteps = 50f, ChannelSteps = 8f;

        /// <inheritdoc />
        public GeometryResult GenerateAndExport(
            int iteration, int variant, Dictionary<string, float> parameters, string outputDirectory, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            ArgumentException.ThrowIfNullOrWhiteSpace(outputDirectory);
            Directory.CreateDirectory(outputDirectory);

            Dictionary<string, List<StlTriangle>> patches = BuildPatches();
            string name = $"Model_Gen{iteration}_Var{variant}";
            string combined = Path.Combine(outputDirectory, $"{name}.stl");
            StlWriter.WriteBinary(combined, patches.Values.SelectMany(t => t).ToList());
            var result = new GeometryResult
            {
                Kind = GeometryKind.SurfaceStl,
                StlPath = combined,
                FluidSeedPoint = new Vector3(-31.3f, 43.7f, 5.9f),
                MeshUnit = "mm"
            };
            foreach ((string patch, List<StlTriangle> tris) in patches)
            {
                string path = Path.Combine(outputDirectory, $"{name}_{patch}.stl");
                StlWriter.WriteBinary(path, tris);
                result.AddSurfacePatch(patch, path);
            }
            result.AddMetric("PortArea_inlet", ChannelSteps * StepMm * StepMm, MetricScaling.Area);
            return result;
        }

        /// <summary>Closed prism (outward normals) with patches <c>inlet</c>, <c>outlet</c>, <c>wall</c>, <c>slip_sides</c>.</summary>
        internal static Dictionary<string, List<StlTriangle>> BuildPatches()
        {
            float h = StepMm, xIn = -UpstreamSteps * h, xOut = DownstreamSteps * h, top = (ChannelSteps + 1f) * h;
            // Counter-clockwise outline in x-y (bottom of the downstream channel at y = 0, step edge at (0, H)).
            // The extra top point makes the side faces two rectangles.
            var p = new[]
            {
                new Vector2(xIn, h), new Vector2(0f, h), new Vector2(0f, 0f), new Vector2(xOut, 0f),
                new Vector2(xOut, h), new Vector2(xOut, top), new Vector2(0f, top), new Vector2(xIn, top)
            };
            string[] edgePatch = { "wall", "wall", "wall", "outlet", "outlet", "wall", "wall", "inlet" };
            var patches = new Dictionary<string, List<StlTriangle>> { ["inlet"] = new(), ["outlet"] = new(), ["wall"] = new(), ["slip_sides"] = new() };
            Vector3 V(int i, float z) => new(p[i].X, p[i].Y, z);
            for (int i = 0; i < p.Length; i++)
            {
                int j = (i + 1) % p.Length;
                List<StlTriangle> t = patches[edgePatch[i]];
                t.Add(new StlTriangle(V(i, 0f), V(j, 0f), V(j, h)));
                t.Add(new StlTriangle(V(i, 0f), V(j, h), V(i, h)));
            }
            foreach (int[] quad in new[] { new[] { 0, 1, 6, 7 }, new[] { 1, 4, 5, 6 }, new[] { 2, 3, 4, 1 } })
            {
                patches["slip_sides"].Add(new StlTriangle(V(quad[0], h), V(quad[1], h), V(quad[2], h)));
                patches["slip_sides"].Add(new StlTriangle(V(quad[0], h), V(quad[2], h), V(quad[3], h)));
                patches["slip_sides"].Add(new StlTriangle(V(quad[0], 0f), V(quad[2], 0f), V(quad[1], 0f)));
                patches["slip_sides"].Add(new StlTriangle(V(quad[0], 0f), V(quad[3], 0f), V(quad[2], 0f)));
            }
            return patches;
        }
    }

    /// <summary>Single-run evaluation; the reattachment length is read from the wall shear stress of the saved case.</summary>
    public sealed class BenchmarkBackstepFitnessCalculator : ObjectiveEvaluatorBase
    {
        private static readonly string[] Names = { "PressureDrop" };

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RequiredMetrics => Names;

        /// <inheritdoc />
        public override IReadOnlyCollection<string> RawComparisonMetrics => Names;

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
