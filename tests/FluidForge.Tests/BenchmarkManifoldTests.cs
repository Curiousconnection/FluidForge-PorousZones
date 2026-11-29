using System.Collections.Generic;
using System.Linq;
using FluidForge.Core;
using FluidForge.Projects.BenchmarkBackstep;
using FluidForge.Projects.BenchmarkManifold;
using Xunit;

namespace FluidForge.Tests
{
    public sealed class BenchmarkManifoldTests
    {
        [Theory]
        [InlineData(90f)]
        [InlineData(700f)]
        public void Surface_Is_Closed_Oriented_Outward_And_Has_The_Analytic_Volume(float firstPortX)
        {
            Dictionary<string, List<StlTriangle>> patches = BenchmarkManifoldGeometryGenerator.BuildPatches(firstPortX, out float length);
            List<StlTriangle> all = patches.Values.SelectMany(t => t).ToList();
            (int open, int nonManifold) = MeshMetrics.CountBoundaryAndNonManifoldEdges(all);
            Assert.Equal(0, open);
            Assert.Equal(0, nonManifold);
            Assert.Equal(7, patches.Count);

            // header + 5 ports (12.5 mm above the crown, plus the saddle below it) + 5 boxes
            double saddle = 0;
            for (int i = 0; i < 200; i++)
                for (int j = 0; j < 200; j++)
                {
                    double x = -5 + (i + 0.5) / 20.0, z = -5 + (j + 0.5) / 20.0;
                    if (x * x + z * z < 25) saddle += (10 - System.Math.Sqrt(100 - z * z)) / 400.0;
                }
            double expected = System.Math.PI * 100 * length + 5 * (System.Math.PI * 25 * 12.5 + saddle + 30.0 * 30 * 30);
            float signed = MeshMetrics.Measure(all).SignedVolume;
            Assert.True(signed > 0f);
            Assert.InRange(signed / expected, 0.997, 1.001);
        }

        [Fact]
        public void Backstep_Is_Closed_And_Has_The_Exact_Volume()
        {
            Dictionary<string, List<StlTriangle>> patches = BenchmarkBackstepGeometryGenerator.BuildPatches();
            List<StlTriangle> all = patches.Values.SelectMany(t => t).ToList();
            (int open, int nonManifold) = MeshMetrics.CountBoundaryAndNonManifoldEdges(all);
            Assert.Equal(0, open);
            Assert.Equal(0, nonManifold);
            Assert.Equal((110 * 8 + 50 * 9) * 12.7 * 12.7 * 12.7 / MeshMetrics.Measure(all).SignedVolume, 1.0, 4);
        }
    }
}
