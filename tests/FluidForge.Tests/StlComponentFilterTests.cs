using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>Mesh dust removal (plan 9.8 item 4 / 9.10): closed components below the volume threshold are dropped.</summary>
    public sealed class StlComponentFilterTests
    {
        private static List<StlTriangle> Cube(Vector3 o, float s)
        {
            Vector3[] p =
            {
                o, o + new Vector3(s, 0, 0), o + new Vector3(s, s, 0), o + new Vector3(0, s, 0),
                o + new Vector3(0, 0, s), o + new Vector3(s, 0, s), o + new Vector3(s, s, s), o + new Vector3(0, s, s)
            };
            int[,] f = { { 0, 2, 1 }, { 0, 3, 2 }, { 4, 5, 6 }, { 4, 6, 7 }, { 0, 1, 5 }, { 0, 5, 4 }, { 1, 2, 6 }, { 1, 6, 5 }, { 2, 3, 7 }, { 2, 7, 6 }, { 3, 0, 4 }, { 3, 4, 7 } };
            var t = new List<StlTriangle>();
            for (int i = 0; i < 12; i++) t.Add(new StlTriangle(p[f[i, 0]], p[f[i, 1]], p[f[i, 2]]));
            return t;
        }

        [Fact]
        public void Dust_Components_Below_One_Cubic_Millimetre_Are_Removed()
        {
            var tris = Cube(Vector3.Zero, 10f);                    // 1000 mm³ part
            tris.AddRange(Cube(new Vector3(20, 0, 0), 0.5f));       // 0.125 mm³ dust
            tris.AddRange(Cube(new Vector3(40, 0, 0), 1.2f));       // 1.728 mm³ kept
            List<StlTriangle> kept = StlComponentFilter.RemoveDust(tris, 1.0f, out int removed);
            Assert.Equal(1, removed);
            Assert.Equal(24, kept.Count);
            Assert.Equal(1001.728, MeshMetrics.Measure(kept).Volume, 2);
        }
    }
}
