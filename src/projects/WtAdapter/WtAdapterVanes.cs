using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.WtAdapter
{
    /// <summary>
    /// Guide vane parameters. Every vane is a thin plate across the reveal (its faces look towards +/- y), spanning the
    /// full height of the duct in z. Positions are fractions of the local duct width in y (0 = reveal, 1 = far wall).
    /// </summary>
    /// <param name="StartFraction">Leading edge as fraction of the transition length (0 = inlet, 1 = heat exchanger).</param>
    /// <param name="InFractions">Position of each vane at its leading edge (ascending, inside 0..1).</param>
    /// <param name="OutFractions">Position of each vane at the heat exchanger (ascending, inside 0..1).</param>
    /// <param name="Camber">Bow of the vane path: f = in + (out - in) * tau + camber * 4 tau (1 - tau).</param>
    public sealed record WtAdapterVaneSet(
        float StartFraction,
        IReadOnlyList<float> InFractions,
        IReadOnlyList<float> OutFractions,
        float Camber,
        float ThicknessMm = 2.0f,
        float TrailingGapMm = 1.0f,
        float WallOverlapMm = 0.8f)
    {
        public int Count => InFractions.Count;
    }

    /// <summary>
    /// Builds every vane as its own closed thin body. In the fluid STL the bodies are part of the <c>wall</c> patch and
    /// reach <see cref="WtAdapterVaneSet.WallOverlapMm"/> into the duct wall, so snappyHexMesh removes their interior
    /// (not connected to the fluid seed point); in the printable part they overlap the shell and the slicer merges them.
    /// </summary>
    public static class WtAdapterVanes
    {
        /// <summary>Superellipse section (half widths, exponent) of the transition at t = 0..1.</summary>
        public static (float Ay, float Az, float N) Section(WtAdapterShape shape, WtAdapterDimensions dims, float t)
        {
            float a0 = dims.InletHalfWidthMm, r1 = dims.ExchangerRadiusMm;
            t = Math.Clamp(t, 0f, 1f);
            float ay = a0 + (r1 - a0) * MathF.Pow(t, shape.ExpansionExponentY);
            float az = a0 + (r1 - a0) * MathF.Pow(t, shape.ExpansionExponentZ);
            float n = MathF.Exp(MathF.Log(dims.InletSquareness)
                + (MathF.Log(2f) - MathF.Log(dims.InletSquareness)) * MathF.Pow(t, shape.CornerExponent));
            return (ay, az, n);
        }

        public static List<List<StlTriangle>> Build(WtAdapterShape shape, WtAdapterDimensions dims, WtAdapterVaneSet vanes)
        {
            var bodies = new List<List<StlTriangle>>(vanes.Count);
            float length = shape.LengthMm;
            float xs = -length + length * Math.Clamp(vanes.StartFraction, 0f, 0.95f);
            float xe = -vanes.TrailingGapMm;
            if (xe - xs < 5f) xs = xe - 5f;
            int steps = Math.Max(8, (int)MathF.Ceiling((xe - xs) / dims.AdapterStationSpacingMm));
            float h = 0.5f * vanes.ThicknessMm;

            for (int v = 0; v < vanes.Count; v++)
            {
                float fin = vanes.InFractions[v], fout = vanes.OutFractions[v];
                var mid = new (float X, float Y, float Zhalf)[steps + 1];
                for (int i = 0; i <= steps; i++)
                {
                    float x = xs + (xe - xs) * i / steps;
                    float t = (x + length) / length;
                    float tau = i / (float)steps;
                    float f = fin + (fout - fin) * tau + vanes.Camber * 4f * tau * (1f - tau);
                    (float ay, float az, float n) = Section(shape, dims, t);
                    float y = 2f * ay * f;
                    float u = MathF.Min(MathF.Abs((y - ay) / ay), 0.999f);
                    float zEdge = az * MathF.Pow(1f - MathF.Pow(u, n), 1f / n);
                    mid[i] = (x, y, zEdge + vanes.WallOverlapMm);
                }

                var rings = new List<Vector3[]>(steps + 1);
                for (int i = 0; i <= steps; i++)
                {
                    int a = Math.Max(0, i - 1), b = Math.Min(steps, i + 1);
                    float slope = (mid[b].Y - mid[a].Y) / MathF.Max(mid[b].X - mid[a].X, 1e-6f);
                    float norm = MathF.Sqrt(1f + slope * slope);
                    float nx = -slope / norm, ny = 1f / norm;
                    (float x, float y, float zh) = mid[i];
                    var lo = new Vector2(x - h * nx, y - h * ny);
                    var hi = new Vector2(x + h * nx, y + h * ny);
                    rings.Add(new[]
                    {
                        new Vector3(lo.X, lo.Y, -zh), new Vector3(hi.X, hi.Y, -zh),
                        new Vector3(hi.X, hi.Y, zh), new Vector3(lo.X, lo.Y, zh)
                    });
                }

                var tris = new List<StlTriangle>();
                for (int s = 0; s + 1 < rings.Count; s++)
                {
                    Vector3[] p = rings[s], q = rings[s + 1];
                    for (int k = 0; k < 4; k++)
                    {
                        int k1 = (k + 1) % 4;
                        tris.Add(new StlTriangle(p[k], p[k1], q[k]));
                        tris.Add(new StlTriangle(p[k1], q[k1], q[k]));
                    }
                }
                Vector3[] r0 = rings[0], rn = rings[^1];
                tris.Add(new StlTriangle(r0[0], r0[2], r0[1])); tris.Add(new StlTriangle(r0[0], r0[3], r0[2]));
                tris.Add(new StlTriangle(rn[0], rn[1], rn[2])); tris.Add(new StlTriangle(rn[0], rn[2], rn[3]));

                if (MeshMetrics.Volume(tris) < 0f)
                    tris = tris.ConvertAll(t => new StlTriangle(t.A, t.C, t.B));
                bodies.Add(tris);
            }
            return bodies;
        }

        /// <summary>
        /// Reads the vane set from the parameters (<c>VaneStart</c>, <c>VaneMid</c> + <c>VaneTilt</c> or <c>VaneIn</c> +
        /// <c>VaneOut</c>, <c>VaneCamber</c>,
        /// for a second vane <c>Vane2InGap</c>, <c>Vane2OutGap</c> as fraction of the remaining width).
        /// </summary>
        public static WtAdapterVaneSet? FromParameters(int count, Dictionary<string, float> p, float thicknessMm)
        {
            if (count <= 0) return null;
            float Read(string k) => p.TryGetValue(k, out float v)
                ? v
                : throw new InvalidOperationException($"[GEOMETRY] Missing vane parameter '{k}' (VaneCount = {count}).");

            // Either VaneMid + VaneTilt (in = mid - tilt, out = mid + tilt) or VaneIn + VaneOut.
            bool midTilt = p.ContainsKey("VaneMid");
            float in1 = midTilt ? Read("VaneMid") - Read("VaneTilt") : Read("VaneIn");
            float out1 = midTilt ? Read("VaneMid") + Read("VaneTilt") : Read("VaneOut");
            // Keep the vane inside the duct with a gap to both walls.
            in1 = Math.Clamp(in1, 0.08f, 0.92f);
            out1 = Math.Clamp(out1, 0.08f, 0.92f);
            var ins = new List<float> { in1 };
            var outs = new List<float> { out1 };
            if (count >= 2)
            {
                const float Max = 0.9f;
                ins.Add(ins[0] + Read("Vane2InGap") * (Max - ins[0]));
                outs.Add(outs[0] + Read("Vane2OutGap") * (Max - outs[0]));
            }
            return new WtAdapterVaneSet(Read("VaneStart"), ins, outs, Read("VaneCamber"), thicknessMm);
        }
    }
}
