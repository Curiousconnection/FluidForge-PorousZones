using System;
using System.Collections.Generic;
using System.Linq;
using FluidForge.Core;
using FluidForge.Projects.WtAdapter;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>Fork project WtAdapter (README_FORK.md): fluid surface, uniformity index and heat exchanger zone.</summary>
    public sealed class WtAdapterTests
    {
        private static readonly WtAdapterDimensions Dims = new();

        public static IEnumerable<object[]> Shapes() => new[]
        {
            new object[] { 90f, 1f, 1f, 1f },
            new object[] { 50f, 0.4f, 3f, 0.3f },
            new object[] { 72f, 3f, 0.4f, 3f },
        };

        [Theory]
        [MemberData(nameof(Shapes))]
        public void Surface_Is_Closed_And_Never_Crosses_The_Reveal(float length, float ey, float ez, float corner)
        {
            WtAdapterSurfaceResult s = WtAdapterSurface.Build(new WtAdapterShape(length, ey, ez, corner), Dims);
            List<StlTriangle> all = s.Patches.Values.SelectMany(p => p).ToList();

            (int open, int nonManifold) = MeshMetrics.CountBoundaryAndNonManifoldEdges(all);
            Assert.Equal(0, open);
            Assert.Equal(0, nonManifold);
            Assert.True(MeshMetrics.Volume(all) > 0f, "surface must be oriented outwards");
            Assert.True(all.SelectMany(t => new[] { t.A, t.B, t.C }).Min(p => p.Y) > -1e-3f);

            float minX = all.Min(t => MathF.Min(t.A.X, MathF.Min(t.B.X, t.C.X)));
            Assert.Equal(-length - Dims.InletStubMm, minX, 3);
        }

        [Theory]
        [MemberData(nameof(Shapes))]
        public void Printable_Part_Is_A_Closed_Solid_With_Wall_Volume(float length, float ey, float ez, float corner)
        {
            var print = new WtAdapterPrintSettings();
            List<StlTriangle> solid = WtAdapterPrintable.Build(new WtAdapterShape(length, ey, ez, corner), Dims, print);

            (int open, int nonManifold) = MeshMetrics.CountBoundaryAndNonManifoldEdges(solid);
            Assert.Equal(0, open);
            Assert.Equal(0, nonManifold);

            // Positive volume (outward orientation) of the right order: wall area ~ 3e4..5e4 mm² times 1.6 mm plus sleeve/spigot.
            float volume = MeshMetrics.Volume(solid);
            Assert.InRange(volume, 3.0e4f, 2.0e5f);

            // Wall side of the reveal stays inside the 2-3 mm gap; spigot starts LengthMm + 15 mm upstream.
            Assert.True(solid.SelectMany(t => new[] { t.A, t.B, t.C }).Min(p => p.Y) > -2.0f);
            Assert.Equal(-length - print.SpigotLengthMm, solid.Min(t => MathF.Min(t.A.X, MathF.Min(t.B.X, t.C.X))), 3);
        }

        [Fact]
        public void Outlet_Fields_Have_Equal_Area_And_Cover_The_Face()
        {
            WtAdapterSurfaceResult s = WtAdapterSurface.Build(new WtAdapterShape(90f, 1f, 1f, 1f), Dims);

            Assert.Equal(WtAdapterSurface.OutletCount, s.OutletAreasMm2.Count);
            float mean = s.OutletAreasMm2.Average();
            Assert.True((s.OutletAreasMm2.Max() - s.OutletAreasMm2.Min()) / mean < 0.01f);

            float face = MathF.PI * Dims.ExchangerRadiusMm * Dims.ExchangerRadiusMm;
            Assert.Equal(1f, s.OutletAreasMm2.Sum() / face, 2);
            Assert.InRange(s.InletAreaMm2, 3500f, 3600f); // superellipse n = 10: about 98.5 % of the square
        }

        [Fact]
        public void Uniformity_Index_Is_One_For_Equal_Shares_And_Drops_For_A_Jet()
        {
            var equal = Enumerable.Repeat(100f / 19f, 19).ToList();
            Assert.Equal(1f, WtAdapterFitnessCalculator.UniformityIndex(equal), 5);

            var jet = Enumerable.Repeat(0f, 19).ToList();
            jet[0] = 100f;                       // everything through the centre field
            Assert.Equal(1f / 19f, WtAdapterFitnessCalculator.UniformityIndex(jet), 4);
        }

        [Fact]
        public void Exchanger_Zone_Matches_Geometry_And_Honeycomb_Data()
        {
            var project = new ProjectConfig();
            PorousZoneOptionsAssert(WtAdapterProject.ExchangerZone(project));

            // 3 mm cells, 0.5 mm walls, +25 % developing flow: about 5.7e6 1/m² (README_FORK.md).
            Assert.InRange(WtAdapterProject.HoneycombDarcy(3f, 0.5f, 1.25f), 5.6e6f, 5.8e6f);
        }

        private static void PorousZoneOptionsAssert(FluidForge.Solvers.OpenFoam.PorousZoneOptions zone)
        {
            Assert.Equal(new[] { 0f, 72.5f, 0f }, zone.Point1Mm);
            Assert.Equal(new[] { 80f, 72.5f, 0f }, zone.Point2Mm);
            Assert.True(zone.RadiusMm > 72.5f);
        }
    }
}
