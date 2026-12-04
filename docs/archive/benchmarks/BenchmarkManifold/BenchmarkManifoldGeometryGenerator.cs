using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.BenchmarkManifold
{
    /// <summary>
    /// Analytic dividing-flow manifold of Tomor and Kristof (2016), without voxels so that the port edges stay sharp:
    /// header Ø 20 mm along +X, five ports Ø 10 mm x 12.5 mm along +Y every 60 mm, closed end 30 mm behind the last port
    /// (scaled from their Fig. 2), each port ends in an open box (all faces but the floor are the outlet patch).
    /// <c>InletLengthDiameters</c> is the header length before the first port axis (4.5 D in the experiment).
    /// </summary>
    public sealed class BenchmarkManifoldGeometryGenerator : IGeometryGenerator
    {
        public const int PortCount = 5;
        public const float HeaderRadiusMm = 10f, PortRadiusMm = 5f, PortLengthMm = 12.5f, PortSpacingMm = 60f, DeadEndMm = 30f;
        private const float PatchHalfLength = 10f, PatchHalfAngle = MathF.PI / 3f, BoxHalf = 15f, BoxHeight = 30f;
        private const int SideCells = 24, RingRows = 8, Around = 144;

        private readonly float _inletLengthDiameters;

        public BenchmarkManifoldGeometryGenerator(ProjectConfig? project = null)
        {
            _inletLengthDiameters = project?.OptimizationTargets != null
                && project.OptimizationTargets.TryGetValue("InletLengthDiameters", out float v) && float.IsFinite(v) && v > 1f ? v : 4.5f;
        }

        /// <inheritdoc />
        public GeometryResult GenerateAndExport(
            int iteration, int variant, Dictionary<string, float> parameters, string outputDirectory, SimulationConfig config)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            ArgumentException.ThrowIfNullOrWhiteSpace(outputDirectory);
            Directory.CreateDirectory(outputDirectory);

            Dictionary<string, List<StlTriangle>> patches = BuildPatches(_inletLengthDiameters * 2f * HeaderRadiusMm, out float length);
            string name = $"Model_Gen{iteration}_Var{variant}";
            string combined = Path.Combine(outputDirectory, $"{name}.stl");
            StlWriter.WriteBinary(combined, patches.Values.SelectMany(t => t).ToList());

            var result = new GeometryResult
            {
                Kind = GeometryKind.SurfaceStl,
                StlPath = combined,
                FluidSeedPoint = new Vector3(0.37f * length, 0.31f, 0.23f),
                MeshUnit = "mm"
            };
            foreach ((string patch, List<StlTriangle> tris) in patches)
            {
                string path = Path.Combine(outputDirectory, $"{name}_{patch}.stl");
                StlWriter.WriteBinary(path, tris);
                result.AddSurfacePatch(patch, path);
            }
            result.AddMetric("PortArea_inlet", MathF.PI * HeaderRadiusMm * HeaderRadiusMm, MetricScaling.Area);
            result.AddMetric("InletLengthDiameters", _inletLengthDiameters, MetricScaling.None);
            return result;
        }

        /// <summary>Builds the closed surface as patches <c>inlet</c>, <c>outlet_01</c>..<c>outlet_05</c>, <c>wall</c> (outward normals).</summary>
        internal static Dictionary<string, List<StlTriangle>> BuildPatches(float firstPortX, out float length)
        {
            length = firstPortX + (PortCount - 1) * PortSpacingMm + DeadEndMm;
            var wall = new List<StlTriangle>();
            var patches = new Dictionary<string, List<StlTriangle>> { ["inlet"] = new(), ["wall"] = wall };

            // Header angles: theta measured from +Y; the port patch covers [-60 deg, +60 deg] with SideCells cells.
            var theta = new float[Around + 1];
            int patchCells = Around / 3;
            for (int j = 0; j <= Around; j++) theta[j] = -PatchHalfAngle + 2f * MathF.PI * (j % Around) / Around; // seam closes bit-identically
            Vector3 Header(float x, float t) => new(x, HeaderRadiusMm * MathF.Cos(t), HeaderRadiusMm * MathF.Sin(t));

            // Axial stations shared by all strips.
            var xs = new List<float>();
            float cursor = 0f;
            void Span(float to, float step)
            {
                int n = Math.Max(1, (int)MathF.Ceiling((to - cursor) / step - 1e-3f));
                for (int i = 1; i <= n; i++) xs.Add(cursor + (to - cursor) * i / n);
                cursor = to;
            }
            xs.Add(0f);
            var patchStart = new int[PortCount];
            for (int p = 0; p < PortCount; p++)
            {
                float x0 = firstPortX + p * PortSpacingMm;
                Span(x0 - PatchHalfLength, 5f);
                patchStart[p] = xs.Count - 1;
                Span(x0 + PatchHalfLength, 2f * PatchHalfLength / SideCells);
            }
            Span(length, 5f);

            for (int i = 0; i + 1 < xs.Count; i++)
            {
                bool inPatch = patchStart.Any(s => i >= s && i < s + SideCells);
                for (int j = inPatch ? patchCells : 0; j < Around; j++)
                    AddQuad(wall, Header(xs[i], theta[j]), Header(xs[i], theta[j + 1]), Header(xs[i + 1], theta[j + 1]), Header(xs[i + 1], theta[j]));
            }

            for (int j = 0; j < Around; j++)
            {
                patches["inlet"].Add(new StlTriangle(new Vector3(0f, 0f, 0f), Header(0f, theta[j + 1]), Header(0f, theta[j])));
                wall.Add(new StlTriangle(new Vector3(length, 0f, 0f), Header(length, theta[j]), Header(length, theta[j + 1])));
            }

            for (int p = 0; p < PortCount; p++)
            {
                var outlet = new List<StlTriangle>();
                patches[$"outlet_{p + 1:D2}"] = outlet;
                AddPort(wall, outlet, firstPortX + p * PortSpacingMm, xs, patchStart[p], theta, patchCells);
            }
            return patches;
        }

        private static void AddPort(
            List<StlTriangle> wall, List<StlTriangle> outlet, float x0, List<float> xs, int start, float[] theta, int patchCells)
        {
            // Rim of the rectangular header patch, counter-clockwise seen from outside (+Y): u = x - x0, v = -R * theta.
            var rim = new List<(float X, float T)>();
            for (int i = 0; i < SideCells; i++) rim.Add((xs[start + i], theta[patchCells]));
            for (int j = patchCells; j > 0; j--) rim.Add((xs[start + SideCells], theta[j]));
            for (int i = SideCells; i > 0; i--) rim.Add((xs[start + i], theta[0]));
            for (int j = 0; j < patchCells; j++) rim.Add((xs[start], theta[j]));
            rim.Reverse();
            int m = rim.Count;

            // Matching point of the port circle (same direction), expressed in (x, z) of the port cross-section.
            var dir = new Vector2[m];
            for (int k = 0; k < m; k++)
                dir[k] = Vector2.Normalize(new Vector2(rim[k].X - x0, HeaderRadiusMm * rim[k].T));

            Vector3 HeaderAt(float x, float t) => new(x, HeaderRadiusMm * MathF.Cos(t), HeaderRadiusMm * MathF.Sin(t));
            Vector3 HoleAt(int k)
            {
                float z = PortRadiusMm * dir[k].Y;
                return new Vector3(x0 + PortRadiusMm * dir[k].X, MathF.Sqrt(HeaderRadiusMm * HeaderRadiusMm - z * z), z);
            }
            Vector3 Ring(int k, int row)
            {
                if (row == 0) return HeaderAt(rim[k].X, rim[k].T);
                if (row == RingRows) return HoleAt(k);
                float holeT = MathF.Asin(PortRadiusMm * dir[k].Y / HeaderRadiusMm), f = row / (float)RingRows;
                return HeaderAt(rim[k].X + (x0 + PortRadiusMm * dir[k].X - rim[k].X) * f, rim[k].T + (holeT - rim[k].T) * f);
            }

            float yTop = HeaderRadiusMm + PortLengthMm;
            Vector3 Top(int k) => new(x0 + PortRadiusMm * dir[k].X, yTop, PortRadiusMm * dir[k].Y);
            var box = new Vector3[m];
            for (int k = 0; k < m; k++)
            {
                // Rim of the box floor: rim point scaled onto the square (corners map to corners).
                float sx = (rim[k].X - x0) / PatchHalfLength, sz = rim[k].T / PatchHalfAngle;
                box[k] = new Vector3(x0 + BoxHalf * sx, yTop, BoxHalf * sz);
            }

            var center = new Vector3(x0, yTop + BoxHeight, 0f);
            for (int k = 0; k < m; k++)
            {
                int n = (k + 1) % m;
                for (int row = 0; row < RingRows; row++)
                    AddQuad(wall, Ring(k, row), Ring(k, row + 1), Ring(n, row + 1), Ring(n, row));
                for (int row = 0; row < 4; row++)
                {
                    Vector3 a0 = Vector3.Lerp(HoleAt(k), Top(k), row / 4f), a1 = Vector3.Lerp(HoleAt(k), Top(k), (row + 1) / 4f);
                    Vector3 b0 = Vector3.Lerp(HoleAt(n), Top(n), row / 4f), b1 = Vector3.Lerp(HoleAt(n), Top(n), (row + 1) / 4f);
                    AddQuad(wall, a0, a1, b1, b0);
                }
                AddQuad(wall, Top(k), box[k], box[n], Top(n));
                Vector3 up = Vector3.UnitY * BoxHeight;
                AddQuad(outlet, box[k], box[k] + up, box[n] + up, box[n]);
                outlet.Add(new StlTriangle(center, box[n] + up, box[k] + up));
            }
        }

        private static void AddQuad(List<StlTriangle> target, Vector3 a, Vector3 b, Vector3 c, Vector3 d)
        {
            target.Add(new StlTriangle(a, b, c));
            target.Add(new StlTriangle(a, c, d));
        }
    }
}
