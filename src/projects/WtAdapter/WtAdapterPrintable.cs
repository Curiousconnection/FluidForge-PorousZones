using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.WtAdapter
{
    /// <summary>Fit and wall settings of the printable part (mm).</summary>
    public sealed record WtAdapterPrintSettings(
        float WallMm = 1.6f,
        float SpigotLengthMm = 15f,
        float SpigotClearanceMm = 0.5f,
        float SleeveLengthMm = 10f,
        float SleeveClearanceMm = 0.3f,
        float StopLedgeMm = 1.5f,
        float SpigotWallMm = 0f);  // 0 = same as WallMm; thinner spigot wall = wider bore in the window channel

    /// <summary>
    /// Printable shell of the transition, built analytically as one closed solid (no voxels):
    /// spigot that slides INTO the 60 x 60 window channel, the optimized transition with constant wall thickness,
    /// a stop ledge and a sleeve that takes the heat exchanger. Same frame as <see cref="WtAdapterSurface"/>.
    /// </summary>
    /// <remarks>
    /// The solid is a tube with an inner and an outer surface: every station along x has an inner and an outer ring
    /// with the same polar sampling. Steps (spigot -> transition, stop ledge, sleeve) are two stations at the same x,
    /// which yields planar annular faces. Both ends are closed with annular caps.
    /// </remarks>
    public static class WtAdapterPrintable
    {
        public static List<StlTriangle> Build(WtAdapterShape shape, WtAdapterDimensions dims, WtAdapterPrintSettings print)
        {
            int nt = dims.PolarSteps;
            float a0 = dims.InletHalfWidthMm;
            float r1 = dims.ExchangerRadiusMm;
            float t = print.WallMm;
            float length = shape.LengthMm;
            float n0 = dims.InletSquareness;

            var inner = new List<Vector3[]>();
            var outer = new List<Vector3[]>();
            void Add(Vector3[] i, Vector3[] o) { inner.Add(i); outer.Add(o); }

            // --- Spigot inside the window channel: outer = channel - clearance, inner = outer - wall ---
            float spigotOuter = a0 - print.SpigotClearanceMm;
            float spigotInner = spigotOuter - (print.SpigotWallMm > 0f ? print.SpigotWallMm : t);
            float xs0 = -length - print.SpigotLengthMm;
            foreach (float x in new[] { xs0, -length })
                Add(WtAdapterSurface.Ring(x, spigotInner, spigotInner, n0, a0, nt),
                    WtAdapterSurface.Ring(x, spigotOuter, spigotOuter, n0, a0, nt));

            // --- Transition: inner = fluid boundary, outer = offset along the surface normal ---
            int steps = Math.Max(8, (int)MathF.Ceiling(length / dims.AdapterStationSpacingMm));
            var fluid = new List<Vector3[]>(steps + 1);
            for (int i = 0; i <= steps; i++)
            {
                float u = i / (float)steps;
                float x = -length + length * u;
                if (i == steps)
                {
                    fluid.Add(WtAdapterSurface.Circle(0f, r1, nt));
                    continue;
                }
                float ay = a0 + (r1 - a0) * MathF.Pow(u, shape.ExpansionExponentY);
                float az = a0 + (r1 - a0) * MathF.Pow(u, shape.ExpansionExponentZ);
                float n = MathF.Exp(MathF.Log(n0) + (MathF.Log(2f) - MathF.Log(n0)) * MathF.Pow(u, shape.CornerExponent));
                fluid.Add(WtAdapterSurface.Ring(x, ay, az, n, ay, nt));
            }
            for (int i = 0; i < fluid.Count; i++)
            {
                Vector3[] off = i == fluid.Count - 1
                    ? WtAdapterSurface.Circle(0f, r1 + t, nt, r1)           // radial at the joint with the sleeve
                    : OffsetRing(fluid, i, t, i == 0);
                float x = fluid[i][0].X;
                if (i == 0)
                {
                    // Shoulder against the channel end: the spigot bore continues 1 station into the body so that the
                    // spigot wall and the body wall overlap (otherwise they would only touch in one plane).
                    Add(WtAdapterSurface.Ring(x, spigotInner, spigotInner, n0, a0, nt), off);
                    continue;
                }
                if (i == 1)
                    Add(WtAdapterSurface.Ring(x, spigotInner, spigotInner, n0, a0, nt), off); // step out to the fluid ring
                Add(fluid[i], off);
            }

            // --- Stop ledge (0 <= x <= wall) and sleeve for the heat exchanger ---
            float ledgeR = r1 - print.StopLedgeMm;
            float sleeveR = r1 + print.SleeveClearanceMm;
            float sleeveOuter = sleeveR + t;
            Add(WtAdapterSurface.Circle(0f, ledgeR, nt, r1), WtAdapterSurface.Circle(0f, sleeveOuter, nt, r1));
            Add(WtAdapterSurface.Circle(t, ledgeR, nt, r1), WtAdapterSurface.Circle(t, sleeveOuter, nt, r1));
            Add(WtAdapterSurface.Circle(t, sleeveR, nt, r1), WtAdapterSurface.Circle(t, sleeveOuter, nt, r1));
            float xEnd = t + print.SleeveLengthMm;
            Add(WtAdapterSurface.Circle(xEnd, sleeveR, nt, r1), WtAdapterSurface.Circle(xEnd, sleeveOuter, nt, r1));

            // --- Assemble: outer tube (outward), inner tube (reversed), annular end caps ---
            var tris = new List<StlTriangle>();
            Tube(outer, nt, tris, reverse: false);
            Tube(inner, nt, tris, reverse: true);
            Cap(inner[0], outer[0], nt, tris, facingPlusX: false);
            Cap(inner[^1], outer[^1], nt, tris, facingPlusX: true);
            return tris;
        }

        /// <summary>Offsets ring <paramref name="i"/> along the 3D surface normal (central differences).</summary>
        private static Vector3[] OffsetRing(List<Vector3[]> rings, int i, float t, bool radialOnly)
        {
            int nt = rings[i].Length;
            Vector3[] prev = rings[Math.Max(0, i - 1)];
            Vector3[] next = rings[Math.Min(rings.Count - 1, i + 1)];
            var result = new Vector3[nt];
            for (int k = 0; k < nt; k++)
            {
                Vector3 tTheta = rings[i][(k + 1) % nt] - rings[i][(k - 1 + nt) % nt];
                Vector3 tX = radialOnly ? Vector3.UnitX : next[k] - prev[k];
                Vector3 n = Vector3.Normalize(Vector3.Cross(tTheta, tX));
                result[k] = rings[i][k] + t * n;
            }
            return result;
        }

        private static void Tube(List<Vector3[]> rings, int nt, List<StlTriangle> tris, bool reverse)
        {
            for (int s = 0; s + 1 < rings.Count; s++)
            {
                Vector3[] p = rings[s], q = rings[s + 1];
                for (int k = 0; k < nt; k++)
                {
                    int k1 = (k + 1) % nt;
                    if (p[k] == q[k] && p[k1] == q[k1]) continue;
                    AddTri(tris, p[k], p[k1], q[k], reverse);
                    AddTri(tris, p[k1], q[k1], q[k], reverse);
                }
            }
        }

        private static void Cap(Vector3[] inner, Vector3[] outer, int nt, List<StlTriangle> tris, bool facingPlusX)
        {
            for (int k = 0; k < nt; k++)
            {
                int k1 = (k + 1) % nt;
                AddTri(tris, inner[k], outer[k], outer[k1], !facingPlusX);
                AddTri(tris, inner[k], outer[k1], inner[k1], !facingPlusX);
            }
        }

        private static void AddTri(List<StlTriangle> tris, Vector3 a, Vector3 b, Vector3 c, bool reverse)
        {
            if (a == b || b == c || a == c) return;
            tris.Add(reverse ? new StlTriangle(a, c, b) : new StlTriangle(a, b, c));
        }
    }
}
