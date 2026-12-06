using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.WtAdapter
{
    /// <summary>Fixed dimensions of the window outlet, the heat exchanger and the inlet stub (mm).</summary>
    public sealed record WtAdapterDimensions(
        float InletHalfWidthMm = 30f,
        float InletSquareness = 10f,
        float ExchangerRadiusMm = 72.5f,
        float ExchangerLengthMm = 80f,
        float InletStubMm = 60f,
        int PolarSteps = 240,
        float AdapterStationSpacingMm = 1f,
        float StubHalfWidthMm = 0f);  // 0 = same as InletHalfWidthMm; smaller = spigot bore with a step at the transition start

    /// <summary>Shape parameters of the transition (the optimized DNA).</summary>
    public sealed record WtAdapterShape(
        float LengthMm,
        float ExpansionExponentY,
        float ExpansionExponentZ,
        float CornerExponent);

    /// <summary>Closed fluid surface split into named patches.</summary>
    public sealed record WtAdapterSurfaceResult(
        IReadOnlyDictionary<string, List<StlTriangle>> Patches,
        Vector3 FluidSeedPoint,
        float InletAreaMm2,
        IReadOnlyList<float> OutletAreasMm2,
        float AdapterWallAreaMm2);

    /// <summary>
    /// Fluid surface of the window-to-heat-exchanger transition, built directly as a triangle mesh (no voxels):
    /// straight square inlet stub, lofted transition, cylindrical heat exchanger section, flat outlet face split into
    /// 19 equal-area fields.
    /// </summary>
    /// <remarks>
    /// Frame (mm): x = flow direction, y = away from the window reveal (reveal plane y = 0), z = along the reveal.
    /// The heat exchanger occupies 0 &lt;= x &lt;= ExchangerLengthMm, the transition -LengthMm &lt;= x &lt;= 0, the inlet stub
    /// lies upstream of it. Every cross section is a superellipse with half widths a_y, a_z and exponent n, centred at
    /// (y = a_y, z = 0), so it always touches the reveal plane and never crosses it.
    /// </remarks>
    public static class WtAdapterSurface
    {
        public const string InletPatch = "inlet";
        public const string WallPatch = "wall";
        public const int OutletCount = 19;

        public static string OutletPatch(int index) => $"outlet_{index:D2}";

        /// <summary>Builds the closed, outward-oriented fluid surface.</summary>
        public static WtAdapterSurfaceResult Build(WtAdapterShape shape, WtAdapterDimensions dims)
        {
            Validate(shape, dims);
            int nt = dims.PolarSteps;
            float a0 = dims.InletHalfWidthMm;
            float r1 = dims.ExchangerRadiusMm;
            float length = shape.LengthMm;

            // --- Stations along x: inlet stub, transition, heat exchanger (all share the polar sampling) ---
            var stations = new List<(float X, Vector3[] Ring)>();
            Vector3[] inletRing = Ring(-length, a0, a0, dims.InletSquareness, a0, nt);

            float aStub = dims.StubHalfWidthMm > 0f ? dims.StubHalfWidthMm : a0;
            bool spigotStep = MathF.Abs(aStub - a0) > 1e-4f;
            int stubSteps = Math.Max(2, (int)MathF.Ceiling(dims.InletStubMm / 10f));
            for (int i = 0; i < stubSteps; i++)
            {
                float x = -length - dims.InletStubMm + dims.InletStubMm * i / stubSteps;
                stations.Add((x, Ring(x, aStub, aStub, dims.InletSquareness, a0, nt)));
            }
            if (spigotStep)  // spigot bore ends at x = -length, then a planar step out to the transition inlet
                stations.Add((-length, Ring(-length, aStub, aStub, dims.InletSquareness, a0, nt)));

            int adapterSteps = Math.Max(8, (int)MathF.Ceiling(length / dims.AdapterStationSpacingMm));
            for (int i = 0; i < adapterSteps; i++)
            {
                float t = i / (float)adapterSteps;
                float x = -length + length * t;
                if (i == 0)
                {
                    stations.Add((x, inletRing));
                    continue;
                }
                float ay = a0 + (r1 - a0) * MathF.Pow(t, shape.ExpansionExponentY);
                float az = a0 + (r1 - a0) * MathF.Pow(t, shape.ExpansionExponentZ);
                float n = MathF.Exp(MathF.Log(dims.InletSquareness)
                    + (MathF.Log(2f) - MathF.Log(dims.InletSquareness)) * MathF.Pow(t, shape.CornerExponent));
                stations.Add((x, Ring(x, ay, az, n, ay, nt)));
            }
            int adapterStart = stubSteps + (spigotStep ? 1 : 0); // index of the transition inlet station at x = -length
            int exchangerStart = stations.Count;    // index of the station at x = 0

            int wtSteps = Math.Max(2, (int)MathF.Ceiling(dims.ExchangerLengthMm / 10f));
            for (int i = 0; i <= wtSteps; i++)
            {
                float x = dims.ExchangerLengthMm * i / wtSteps;
                stations.Add((x, Circle(x, r1, nt)));
            }

            // --- Side wall ---
            var wall = new List<StlTriangle>();
            float adapterWallArea = 0f;
            for (int s = 0; s + 1 < stations.Count; s++)
            {
                Vector3[] p = stations[s].Ring;
                Vector3[] q = stations[s + 1].Ring;
                for (int k = 0; k < nt; k++)
                {
                    int k1 = (k + 1) % nt;
                    var t1 = new StlTriangle(p[k], p[k1], q[k]);
                    var t2 = new StlTriangle(p[k1], q[k1], q[k]);
                    wall.Add(t1);
                    wall.Add(t2);
                    if (s >= adapterStart && s < exchangerStart)
                        adapterWallArea += Area(t1) + Area(t2);
                }
            }

            // --- Inlet cap (normal -x): fan around the centre of the square ---
            Vector3[] first = stations[0].Ring;
            var inletCenter = new Vector3(stations[0].X, a0, 0f);
            var inlet = new List<StlTriangle>(nt);
            for (int k = 0; k < nt; k++)
                inlet.Add(new StlTriangle(inletCenter, first[(k + 1) % nt], first[k]));

            // --- Outlet face (normal +x): polar grid whose rings and spokes contain all field boundaries ---
            Vector3[] last = stations[^1].Ring;
            float xOut = stations[^1].X;
            var outlets = BuildOutletFace(xOut, r1, last, nt);

            var patches = new Dictionary<string, List<StlTriangle>>(StringComparer.OrdinalIgnoreCase)
            {
                [InletPatch] = inlet,
                [WallPatch] = wall
            };
            for (int i = 0; i < OutletCount; i++)
                patches[OutletPatch(i + 1)] = outlets[i];

            Vector3 seed = new(-length - 0.5f * dims.InletStubMm, a0, 0f);
            return new WtAdapterSurfaceResult(
                patches,
                seed,
                inlet.Sum(Area),
                outlets.Select(o => o.Sum(Area)).ToList(),
                adapterWallArea);
        }

        /// <summary>
        /// Equal-area fields: centre disc (1), inner ring of 6 sectors, outer ring of 12 sectors.
        /// Field radii r = R * sqrt(1/19) and R * sqrt(7/19).
        /// </summary>
        internal static List<StlTriangle>[] BuildOutletFace(float x, float radius, Vector3[] rim, int nt)
        {
            if (nt % 12 != 0) throw new ArgumentException("PolarSteps must be a multiple of 12.", nameof(nt));

            float rA = radius * MathF.Sqrt(1f / OutletCount);
            float rB = radius * MathF.Sqrt(7f / OutletCount);
            var radii = new List<float>();
            AddRange(radii, 0f, rA, 4);
            AddRange(radii, rA, rB, 5);
            AddRange(radii, rB, radius, 6);
            radii.Add(radius);

            var center = new Vector3(x, radius, 0f);
            var rings = new List<Vector3[]>();
            for (int j = 1; j < radii.Count - 1; j++)
                rings.Add(Circle(x, radii[j], nt, radius));
            rings.Add(rim);

            var fields = new List<StlTriangle>[OutletCount];
            for (int i = 0; i < OutletCount; i++) fields[i] = new List<StlTriangle>();

            int Field(int k, float rMid)
            {
                float theta = 2f * MathF.PI * (k + 0.5f) / nt;
                if (rMid < rA) return 0;
                if (rMid < rB) return 1 + (int)(theta / (MathF.PI / 3f));
                return 7 + (int)(theta / (MathF.PI / 6f));
            }

            Vector3[] innermost = rings[0];
            for (int k = 0; k < nt; k++)
                fields[0].Add(new StlTriangle(center, innermost[k], innermost[(k + 1) % nt]));

            for (int j = 0; j + 1 < rings.Count; j++)
            {
                Vector3[] a = rings[j];
                Vector3[] b = rings[j + 1];
                float rMid = 0.5f * (radii[j + 1] + radii[j + 2]);
                for (int k = 0; k < nt; k++)
                {
                    int k1 = (k + 1) % nt;
                    int f = Field(k, rMid);
                    fields[f].Add(new StlTriangle(a[k], b[k], b[k1]));
                    fields[f].Add(new StlTriangle(a[k], b[k1], a[k1]));
                }
            }
            return fields;
        }

        private static void AddRange(List<float> radii, float from, float to, int steps)
        {
            for (int i = 0; i < steps; i++) radii.Add(from + (to - from) * i / steps);
        }

        /// <summary>Superellipse ring centred at (y = yc, z = 0); for n = 2 the points equal <see cref="Circle"/>.</summary>
        internal static Vector3[] Ring(float x, float ay, float az, float n, float yc, int nt)
        {
            var ring = new Vector3[nt];
            float e = 2f / n;
            for (int k = 0; k < nt; k++)
            {
                float theta = 2f * MathF.PI * k / nt;
                float c = MathF.Cos(theta), s = MathF.Sin(theta);
                float cy = MathF.Sign(c) * MathF.Pow(MathF.Abs(c), e);
                float sz = MathF.Sign(s) * MathF.Pow(MathF.Abs(s), e);
                ring[k] = new Vector3(x, yc + ay * cy, az * sz);
            }
            return ring;
        }

        /// <summary>Circle of radius <paramref name="r"/> around (y = <paramref name="centerY"/>, z = 0).</summary>
        internal static Vector3[] Circle(float x, float r, int nt, float? centerY = null)
        {
            float yc = centerY ?? r;
            var ring = new Vector3[nt];
            for (int k = 0; k < nt; k++)
            {
                float theta = 2f * MathF.PI * k / nt;
                ring[k] = new Vector3(x, yc + r * MathF.Cos(theta), r * MathF.Sin(theta));
            }
            return ring;
        }

        internal static float Area(StlTriangle t) => 0.5f * Vector3.Cross(t.B - t.A, t.C - t.A).Length();

        private static void Validate(WtAdapterShape shape, WtAdapterDimensions dims)
        {
            if (!(shape.LengthMm > 0f)) throw new ArgumentOutOfRangeException(nameof(shape), "LengthMm must be > 0.");
            foreach ((string name, float v) in new[]
                     {
                         ("ExpansionExponentY", shape.ExpansionExponentY),
                         ("ExpansionExponentZ", shape.ExpansionExponentZ),
                         ("CornerExponent", shape.CornerExponent)
                     })
            {
                if (!float.IsFinite(v) || v <= 0f)
                    throw new ArgumentOutOfRangeException(nameof(shape), $"{name} must be finite and > 0 (got {v}).");
            }
            if (dims.PolarSteps % 12 != 0)
                throw new ArgumentOutOfRangeException(nameof(dims), "PolarSteps must be a multiple of 12.");
            if (dims.InletSquareness < 2f)
                throw new ArgumentOutOfRangeException(nameof(dims), "InletSquareness must be >= 2.");
        }
    }
}
