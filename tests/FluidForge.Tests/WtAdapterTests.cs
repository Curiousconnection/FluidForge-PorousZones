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

        private static void AssertClosedAndConsistentlyOriented(List<StlTriangle> tris)
        {
            var directed = new Dictionary<(System.Numerics.Vector3, System.Numerics.Vector3), int>();
            foreach (StlTriangle t in tris)
                foreach ((System.Numerics.Vector3 a, System.Numerics.Vector3 b) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                    directed[(a, b)] = directed.TryGetValue((a, b), out int n) ? n + 1 : 1;
            foreach (KeyValuePair<(System.Numerics.Vector3, System.Numerics.Vector3), int> e in directed)
            {
                Assert.Equal(1, e.Value);
                Assert.True(directed.ContainsKey((e.Key.Item2, e.Key.Item1)), "open or inconsistently oriented edge");
            }
            Assert.True(MeshMetrics.Volume(tris) > 0f);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void Vanes_Are_Closed_Bodies_Inside_The_Duct_And_Do_Not_Cross(int count)
        {
            var shape = new WtAdapterShape(88f, 1.62f, 2.65f, 1.1f);
            var p = new Dictionary<string, float>
            {
                ["VaneStart"] = 0.3f, ["VaneIn"] = 0.4f, ["VaneOut"] = 0.55f, ["VaneCamber"] = 0.1f,
                ["Vane2InGap"] = 0.5f, ["Vane2OutGap"] = 0.5f
            };
            WtAdapterVaneSet set = WtAdapterVanes.FromParameters(count, p, 2f)!;
            List<List<StlTriangle>> bodies = WtAdapterVanes.Build(shape, Dims, set);

            Assert.Equal(count, bodies.Count);
            foreach (List<StlTriangle> body in bodies)
            {
                AssertClosedAndConsistentlyOriented(body);
                IEnumerable<System.Numerics.Vector3> pts = body.SelectMany(t => new[] { t.A, t.B, t.C });
                Assert.True(pts.Max(v => v.X) <= 0f, "vane must end before the heat exchanger");
                Assert.True(pts.Min(v => v.Y) > 0f, "vane must stay off the reveal wall");
            }
            if (count == 2)
            {
                // second vane lies further from the reveal than the first everywhere
                float Y(List<StlTriangle> b, float x) => b.SelectMany(t => new[] { t.A, t.B, t.C })
                    .Where(v => MathF.Abs(v.X - x) < 0.6f).Average(v => v.Y);
                foreach (float x in new[] { -55f, -30f, -5f })
                    Assert.True(Y(bodies[1], x) > Y(bodies[0], x) + 3f);
            }
        }

        [Fact]
        public void Two_Vanes_With_Mid_And_Tilt_Never_Cross()
        {
            var shape = new WtAdapterShape(88f, 1.62f, 2.65f, 1.1f);
            // vane 2 asks to sit right on top of vane 1 -> must be pushed to the reveal side
            var p = new Dictionary<string, float>
            {
                ["VaneStart"] = 0.6f, ["VaneMid"] = 0.55f, ["VaneTilt"] = -0.1f, ["VaneCamber"] = 0f,
                ["Vane2Start"] = 0.5f, ["Vane2Mid"] = 0.5f, ["Vane2Tilt"] = 0.12f, ["Vane2Camber"] = 0.05f
            };
            WtAdapterVaneSet set = WtAdapterVanes.FromParameters(2, p, 2f)!;
            Assert.True(set.InFractions[1] <= set.InFractions[0] - 0.099f);
            Assert.True(set.OutFractions[1] <= set.OutFractions[0] - 0.099f);

            List<List<StlTriangle>> bodies = WtAdapterVanes.Build(shape, Dims, set);
            foreach (List<StlTriangle> body in bodies) AssertClosedAndConsistentlyOriented(body);
        }

        [Fact]
        public void Coefficient_Of_Variation_Weights_A_Single_Outlier_More_Than_A_Broad_Scatter()
        {
            var scatter = Enumerable.Range(0, 19).Select(i => i == 18 ? 1f : (i % 2 == 0 ? 0.9f : 1.1f)).ToList();
            var outlier = Enumerable.Repeat(1f, 19).ToList();
            outlier[0] = 1.9f;
            Assert.Equal(0f, WtAdapterFitnessCalculator.CoefficientOfVariation(Enumerable.Repeat(1f, 19).ToList()), 6);
            Assert.True(WtAdapterFitnessCalculator.CoefficientOfVariation(outlier)
                        > WtAdapterFitnessCalculator.CoefficientOfVariation(scatter));
        }

        [Fact]
        public void Spigot_Inlet_Is_Narrower_And_Still_Closed()
        {
            var dims = Dims with { StubHalfWidthMm = 27.9f };
            WtAdapterSurfaceResult s = WtAdapterSurface.Build(new WtAdapterShape(88f, 1.62f, 2.65f, 1.1f), dims);
            List<StlTriangle> all = s.Patches.Values.SelectMany(p => p).ToList();

            (int open, int nonManifold) = MeshMetrics.CountBoundaryAndNonManifoldEdges(all);
            Assert.Equal(0, open);
            Assert.Equal(0, nonManifold);
            Assert.InRange(s.InletAreaMm2, 0.97f * 55.8f * 55.8f, 55.8f * 55.8f);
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
