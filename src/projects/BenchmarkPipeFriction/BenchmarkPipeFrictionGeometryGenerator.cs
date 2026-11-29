using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.BenchmarkPipeFriction
{
    /// <summary>
    /// Analytic straight cylinder (no voxels): inlet at x = 0, outlet at x = <c>LengthDiameters</c> * D. Friction scales with
    /// D^5, so the cross-section must not carry voxel or rim errors.
    /// </summary>
    public sealed class BenchmarkPipeFrictionGeometryGenerator : IGeometryGenerator
    {
        public const float DefaultPipeRadiusMm = 15.0f;
        public const float DefaultLengthDiameters = 60.0f;
        private const int Segments = 360;

        private readonly float _pipeRadiusMm;
        private readonly float _lengthDiameters;

        public BenchmarkPipeFrictionGeometryGenerator(ProjectConfig? project = null)
        {
            _pipeRadiusMm = ReadPositiveTarget(project, "PipeRadiusMm", DefaultPipeRadiusMm);
            _lengthDiameters = ReadPositiveTarget(project, "LengthDiameters", DefaultLengthDiameters);
        }

        /// <inheritdoc />
        public GeometryResult GenerateAndExport(
            int iteration, int variant, Dictionary<string, float> parameters, string outputDirectory, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            ArgumentException.ThrowIfNullOrWhiteSpace(outputDirectory);
            Directory.CreateDirectory(outputDirectory);

            float scale = parameters.TryGetValue("RadiusScale", out float s) ? s : 1.0f;
            float radius = _pipeRadiusMm * scale;
            float length = 2f * _pipeRadiusMm * _lengthDiameters;

            var ring = new Vector2[Segments];
            for (int i = 0; i < Segments; i++)
            {
                double a = 2.0 * Math.PI * i / Segments;
                ring[i] = new Vector2((float)(radius * Math.Cos(a)), (float)(radius * Math.Sin(a)));
            }

            var inlet = new List<StlTriangle>(Segments);
            var outlet = new List<StlTriangle>(Segments);
            var wall = new List<StlTriangle>();
            int rows = Math.Max(1, (int)MathF.Round(_lengthDiameters));
            Vector3 P(float x, int i) => new(x, ring[i % Segments].X, ring[i % Segments].Y);

            for (int i = 0; i < Segments; i++)
            {
                inlet.Add(new StlTriangle(new Vector3(0f, 0f, 0f), P(0f, i + 1), P(0f, i)));
                outlet.Add(new StlTriangle(new Vector3(length, 0f, 0f), P(length, i), P(length, i + 1)));
                for (int k = 0; k < rows; k++)
                {
                    float x0 = length * k / rows;
                    float x1 = length * (k + 1) / rows;
                    wall.Add(new StlTriangle(P(x0, i), P(x1, i + 1), P(x1, i)));
                    wall.Add(new StlTriangle(P(x0, i), P(x0, i + 1), P(x1, i + 1)));
                }
            }

            var all = new List<StlTriangle>(inlet.Count + outlet.Count + wall.Count);
            all.AddRange(inlet);
            all.AddRange(outlet);
            all.AddRange(wall);

            string name = $"Model_Gen{iteration}_Var{variant}";
            string combined = Path.Combine(outputDirectory, $"{name}.stl");
            StlWriter.WriteBinary(combined, all);

            var result = new GeometryResult
            {
                Kind = GeometryKind.SurfaceStl,
                StlPath = combined,
                FluidSeedPoint = new Vector3(0.5f * length + 0.1f, 0.3f, 0.2f),
                MeshUnit = "mm"
            };
            foreach ((string patch, List<StlTriangle> tris) in new[] { ("inlet", inlet), ("outlet", outlet), ("wall", wall) })
            {
                string path = Path.Combine(outputDirectory, $"{name}_{patch}.stl");
                StlWriter.WriteBinary(path, tris);
                result.AddSurfacePatch(patch, path);
            }

            double area = Math.PI * radius * radius;
            result.AddMetric("Volume", (float)(area * length), MetricScaling.Volume);
            result.AddMetric("PortArea_inlet", (float)area, MetricScaling.Area);
            result.AddMetric("LengthDiameters", _lengthDiameters, MetricScaling.None);
            return result;
        }

        private static float ReadPositiveTarget(ProjectConfig? project, string key, float fallback)
        {
            if (project?.OptimizationTargets == null || !project.OptimizationTargets.TryGetValue(key, out float value))
                return fallback;
            if (!float.IsFinite(value) || value <= 0f)
            {
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} BenchmarkPipeFriction OptimizationTargets.{key} must be finite and > 0 (got {value}).");
            }
            return value;
        }
    }
}
