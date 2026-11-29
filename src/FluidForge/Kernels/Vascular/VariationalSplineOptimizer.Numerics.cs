using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>Numerical building blocks of <see cref="VariationalSplineOptimizer"/>: radius law, cubic B-spline basis, fitting and vector math.</summary>
    public static partial class VariationalSplineOptimizer
    {
        /// <summary>Single radius / end-fade law along true arc length, shared by the optimizer (lagged) and the final geometry.</summary>
        private readonly struct RadiusLaw
        {
            private readonly float _rStart, _rNom, _rEnd, _lS, _lE, _len, _end, _bore; private readonly bool _linS, _linE, _fadeS, _fadeE;
            public RadiusLaw(EdgeData ed, VascularGraphEdge orig, float totalLen, bool fadeS, bool fadeE, float maxTaperSlope)
                : this((float)ed.StartRadiusMm, orig.NominalRadiusMm > 0f ? orig.NominalRadiusMm : orig.RadiiMm.Count > 2 ? orig.RadiiMm[orig.RadiiMm.Count / 2] : (float)ed.RNom,
                    (float)ed.EndRadiusMm, orig.EndBoreMm, totalLen, fadeS, fadeE, maxTaperSlope) { }
            public RadiusLaw(float rStart, float rNom, float rEnd, float endBoreMm, float totalLen, bool fadeS, bool fadeE, float maxTaperSlope)
            {
                float slopeSafe = 0.90f * maxTaperSlope; _len = MathF.Max(1e-3f, totalLen); _rStart = rStart; _rEnd = rEnd; _rNom = rNom;
                _bore = MathF.Min(MathF.Max(0f, endBoreMm), 0.5f * _len); _end = _len - _bore;
                float drS = MathF.Abs(_rStart - _rNom), drE = MathF.Abs(_rNom - _rEnd);
                float lS = drS > 1e-4f ? MathF.Max(1.8f * _rNom, (1.5f / slopeSafe) * drS) : 0f, lE = drE > 1e-4f ? MathF.Max(1.8f * _rEnd, (1.5f / slopeSafe) * drE) : 0f;
                if (lS + lE > 0.98f * _end && drS + drE > 1e-4f) { lS = 0.98f * _end * (drS / (drS + drE)); lE = 0.98f * _end - lS; }
                _lS = lS; _lE = lE; _linS = lS > 1e-4f && 1.5f * drS / lS > maxTaperSlope * 0.95f; _linE = lE > 1e-4f && 1.5f * drE / lE > maxTaperSlope * 0.95f;
                _fadeS = fadeS; _fadeE = fadeE;
            }
            public float Evaluate(float s, out float fade)
            {
                float r = _rNom;
                if (_bore > 0f && s >= _end) r = _rEnd;
                else if (_lS > 1e-4f && s < _lS) { float t = Math.Clamp(s / _lS, 0f, 1f); r = _rStart + (_rNom - _rStart) * (_linS ? t : CrossSectionSpec.SmoothStep(t)); }
                else if (_lE > 1e-4f && _end - s < _lE) { float t = Math.Clamp((s - (_end - _lE)) / _lE, 0f, 1f); r = _rNom + (_rEnd - _rNom) * (_linE ? t : CrossSectionSpec.SmoothStep(t)); }
                float uN = s / _len;
                fade = (_fadeS ? CrossSectionSpec.SmoothStep(uN / 0.12f) : 1.0f) * (_fadeE ? 1.0f - CrossSectionSpec.SmoothStep((uN - 0.82f) / 0.18f) : 1.0f);
                return r;
            }
        }

        /// <summary>Radii of a channel with a fixed end bore at the arc lengths of <paramref name="points"/> (same law as the final geometry).</summary>
        internal static float[] FixedBoreRadii(IReadOnlyList<Vector3> points, float rStart, float rNom, float rEnd, float endBoreMm, float maxTaperSlope)
        {
            var arcs = new float[points.Count];
            for (int k = 1; k < arcs.Length; k++) arcs[k] = arcs[k - 1] + Vector3.Distance(points[k - 1], points[k]);
            var law = new RadiusLaw(rStart, rNom, rEnd, endBoreMm, arcs[^1], false, false, maxTaperSlope);
            var radii = new float[arcs.Length];
            for (int k = 0; k < radii.Length; k++) radii[k] = law.Evaluate(arcs[k], out _);
            return radii;
        }

        /// <summary>
        /// Junction force-balance exponent from the opening angle theta of a symmetric split: with Q_p = 2 Q_c the balance
        /// Q_p^a = 2 Q_c^a cos(theta/2) gives cos(theta/2) = 2^(a-1). Murray's minimum-work law (theta ~ 75 deg) gives a ~ 2/3, the classic laminar Murray exponent.
        /// </summary>
        internal static double JunctionExponent(double openingAngleDeg)
            => Math.Clamp(1.0 + Math.Log2(Math.Cos(0.5 * Math.Clamp(openingAngleDeg, 20.0, 150.0) * Math.PI / 180.0)), 0.05, 0.99);

        private static void ClosestSegmentParams(Vec3d p1, Vec3d q1, Vec3d p2, Vec3d q2, out double s, out double t)
        {
            Vec3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2; double a = d1.LengthSquared(), e = d2.LengthSquared(), f = Vec3d.Dot(d2, r);
            if (a <= 1e-12 && e <= 1e-12) { s = 0.0; t = 0.0; return; }
            if (a <= 1e-12) { s = 0.0; t = Math.Clamp(f / e, 0.0, 1.0); return; }
            double c = Vec3d.Dot(d1, r); if (e <= 1e-12) { t = 0.0; s = Math.Clamp(-c / a, 0.0, 1.0); return; }
            double b = Vec3d.Dot(d1, d2), denom = a * e - b * b; s = denom > 1e-12 ? Math.Clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0; t = (b * s + f) / e;
            if (t < 0.0) { t = 0.0; s = Math.Clamp(-c / a, 0.0, 1.0); } else if (t > 1.0) { t = 1.0; s = Math.Clamp((b - c) / a, 0.0, 1.0); }
        }
        private static Vec3d CentralFd3(Vec3d x, Func<Vec3d, double> fn) => new((fn(x + new Vec3d(FdEps, 0, 0)) - fn(x - new Vec3d(FdEps, 0, 0))) / (2.0 * FdEps), (fn(x + new Vec3d(0, FdEps, 0)) - fn(x - new Vec3d(0, FdEps, 0))) / (2.0 * FdEps), (fn(x + new Vec3d(0, 0, FdEps)) - fn(x - new Vec3d(0, 0, FdEps))) / (2.0 * FdEps));
        private static void EvaluateCubicBSplineBasis(int nCtrl, double u, Span<double> b0, Span<double> b1, Span<double> b2)
        {
            const int p = 3; int nKnots = nCtrl + p + 1, nSpans = nCtrl - p; Span<double> t = stackalloc double[nKnots];
            for (int i = 0; i <= p; i++) t[i] = 0.0; for (int i = 1; i < nSpans; i++) t[p + i] = i / (double)nSpans; for (int i = nCtrl; i < nKnots; i++) t[i] = 1.0;
            Span<double> n0 = stackalloc double[nCtrl + 3]; Span<double> n1 = stackalloc double[nCtrl + 2]; Span<double> n2 = stackalloc double[nCtrl + 1]; Span<double> d1N2 = stackalloc double[nCtrl + 1];
            n0.Clear(); n1.Clear(); n2.Clear(); b0.Clear(); b1.Clear(); b2.Clear();
            double uc = Math.Clamp(u, 0.0, 1.0); n0[uc >= 1.0 ? nCtrl - 1 : p + Math.Min(nSpans - 1, (int)(uc * nSpans))] = 1.0;
            for (int i = 0; i < nCtrl + 2; i++) { double d1 = t[i + 1] - t[i], d2 = t[i + 2] - t[i + 1]; n1[i] = (d1 > 0.0 ? (uc - t[i]) / d1 * n0[i] : 0.0) + (d2 > 0.0 ? (t[i + 2] - uc) / d2 * n0[i + 1] : 0.0); }
            for (int i = 0; i < nCtrl + 1; i++) { double d1 = t[i + 2] - t[i], d2 = t[i + 3] - t[i + 1]; n2[i] = (d1 > 0.0 ? (uc - t[i]) / d1 * n1[i] : 0.0) + (d2 > 0.0 ? (t[i + 3] - uc) / d2 * n1[i + 1] : 0.0); d1N2[i] = 2.0 * ((d1 > 0.0 ? n1[i] / d1 : 0.0) - (d2 > 0.0 ? n1[i + 1] / d2 : 0.0)); }
            for (int i = 0; i < nCtrl; i++) { double d1 = t[i + 3] - t[i], d2 = t[i + 4] - t[i + 1]; b0[i] = (d1 > 0.0 ? (uc - t[i]) / d1 * n2[i] : 0.0) + (d2 > 0.0 ? (t[i + 4] - uc) / d2 * n2[i + 1] : 0.0); b1[i] = 3.0 * ((d1 > 0.0 ? n2[i] / d1 : 0.0) - (d2 > 0.0 ? n2[i + 1] / d2 : 0.0)); b2[i] = 3.0 * ((d1 > 0.0 ? d1N2[i] / d1 : 0.0) - (d2 > 0.0 ? d1N2[i + 1] / d2 : 0.0)); }
        }
        private static Vec3d[] FitInteriorControlPoints(IReadOnlyList<Vector3> pts, int nCtrl, int kFree, Vec3d c0, Vec3d c1, Vec3d cN2, Vec3d cN1)
        {
            const int S = 20; var ata = new double[kFree, kFree]; var bx = new double[kFree]; var by = new double[kFree]; var bz = new double[kFree];
            Span<double> b0 = stackalloc double[nCtrl]; Span<double> b1 = stackalloc double[nCtrl]; Span<double> b2 = stackalloc double[nCtrl];
            for (int s = 0; s < S; s++)
            {
                double u = (s + 0.5) / S; EvaluateCubicBSplineBasis(nCtrl, u, b0, b1, b2);
                Vec3d tgt = SamplePolyline(pts, u) - (b0[0] * c0 + b0[1] * c1 + b0[nCtrl - 2] * cN2 + b0[nCtrl - 1] * cN1);
                for (int r = 0; r < kFree; r++) { double br = b0[r + 2]; bx[r] += br * tgt.X; by[r] += br * tgt.Y; bz[r] += br * tgt.Z; for (int col = 0; col < kFree; col++) ata[r, col] += br * b0[col + 2]; }
            }
            for (int r = 0; r < kFree; r++) ata[r, r] += 1e-4;
            double[] qx = SolveLinear(ata, bx), qy = SolveLinear(ata, by), qz = SolveLinear(ata, bz);
            var res = new Vec3d[kFree]; for (int i = 0; i < kFree; i++) res[i] = new Vec3d(qx[i], qy[i], qz[i]); return res;
        }
        private static void ApplyInitialBalanceDeflection(Vec3d[] qInit, Vec3d c0, Vec3d cN1, double tgtL, double lInit, VascularProblemSpec problem)
        {
            Vec3d chord = (cN1 - c0).NormalizedOr(new Vec3d(1, 0, 0)), up = Vec3d.From(problem.RoutingUpAxis).NormalizedOr(new Vec3d(0, 0, 1));
            Vec3d lat1 = Vec3d.Cross(chord, up); if (lat1.LengthSquared() < 1e-4) lat1 = Vec3d.Cross(chord, new Vec3d(0, 1, 0));
            lat1 = lat1.NormalizedOr(new Vec3d(0, 1, 0)); Vec3d lat2 = Vec3d.Cross(chord, lat1).NormalizedOr(new Vec3d(0, 0, 1)), mid = 0.5 * (c0 + cN1), bestDir = lat1;
            float bestClr = float.NegativeInfinity; Span<Vec3d> cand = stackalloc Vec3d[] { lat1, -lat1, lat2, -lat2 };
            for (int i = 0; i < cand.Length; i++)
            {
                Vector3 pr = (mid + 3.0 * cand[i]).ToVector3(); float clr = problem.KeepIn != null ? problem.KeepIn.EvaluateDistanceAndGradient(pr, out _) : 100f;
                for (int o = 0; o < problem.Obstacles.Count; o++) clr = MathF.Min(clr, problem.Obstacles[o].Sdf.EvaluateDistanceAndGradient(pr, out _) - problem.Obstacles[o].RequiredClearanceMm);
                if (clr > bestClr) { bestClr = clr; bestDir = cand[i]; }
            }
            double amp = Math.Min(4.0, 0.18 * Math.Sqrt(Math.Max(0.0, tgtL * tgtL - lInit * lInit)));
            for (int i = 0; i < qInit.Length; i++) qInit[i] += (amp * Math.Sin(Math.PI * (i + 1) / (qInit.Length + 1))) * bestDir;
        }
        private static double[] SolveLinear(double[,] aIn, double[] bIn)
        {
            int n = bIn.Length; var a = (double[,])aIn.Clone(); var b = (double[])bIn.Clone();
            for (int k = 0; k < n; k++)
            {
                int piv = k; for (int i = k + 1; i < n; i++) if (Math.Abs(a[i, k]) > Math.Abs(a[piv, k])) piv = i;
                if (piv != k) { for (int j = k; j < n; j++) (a[k, j], a[piv, j]) = (a[piv, j], a[k, j]); (b[k], b[piv]) = (b[piv], b[k]); }
                double diag = Math.Abs(a[k, k]) > 1e-12 ? a[k, k] : 1e-12;
                for (int i = k + 1; i < n; i++) { double f = a[i, k] / diag; for (int j = k + 1; j < n; j++) a[i, j] -= f * a[k, j]; b[i] -= f * b[k]; }
            }
            var x = new double[n]; for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int j = i + 1; j < n; j++) s -= a[i, j] * x[j]; x[i] = s / (Math.Abs(a[i, i]) > 1e-12 ? a[i, i] : 1e-12); }
            return x;
        }
        /// <summary>Unit direction of a polyline leaving its start (<paramref name="fromStart"/>) or arriving at its end, measured over arc <paramref name="arc"/>.</summary>
        private static Vec3d PolylineEndDirection(IReadOnlyList<Vector3> pts, bool fromStart, double arc)
        {
            if (pts.Count < 2) return new Vec3d(1, 0, 0);
            double total = ComputePolylineLength(pts), a = Math.Min(arc, 0.4 * total), u = total > 1e-6 ? a / total : 1.0;
            Vec3d d = fromStart ? SamplePolyline(pts, u) - Vec3d.From(pts[0]) : Vec3d.From(pts[^1]) - SamplePolyline(pts, 1.0 - u);
            return d.NormalizedOr(Vec3d.From(fromStart ? pts[1] - pts[0] : pts[^1] - pts[^2]).NormalizedOr(new Vec3d(1, 0, 0)));
        }
        private static double ComputePolylineLength(IReadOnlyList<Vector3> pts) { double s = 0.0; for (int i = 1; i < pts.Count; i++) s += Vector3.Distance(pts[i - 1], pts[i]); return s; }
        private static Vec3d SamplePolyline(IReadOnlyList<Vector3> pts, double u) { if (pts.Count == 0) return default; if (pts.Count == 1) return Vec3d.From(pts[0]); double total = ComputePolylineLength(pts); if (total <= 1e-6) return Vec3d.From(pts[0]); double target = Math.Clamp(u, 0.0, 1.0) * total, acc = 0.0; for (int i = 1; i < pts.Count; i++) { double ds = Vector3.Distance(pts[i - 1], pts[i]); if (acc + ds >= target && ds > 1e-6) return Vec3d.From(Vector3.Lerp(pts[i - 1], pts[i], (float)((target - acc) / ds))); acc += ds; } return Vec3d.From(pts[^1]); }
        private static float SampleFloatList(IReadOnlyList<float> vals, double u, float fallback) { if (vals == null || vals.Count == 0) return fallback; if (vals.Count == 1) return vals[0]; double pos = Math.Clamp(u, 0.0, 1.0) * (vals.Count - 1); int i0 = Math.Min(vals.Count - 2, (int)pos); return vals[i0] + (float)(pos - i0) * (vals[i0 + 1] - vals[i0]); }
        private static double Sigmoid(double x) => x >= 0.0 ? 1.0 / (1.0 + Math.Exp(-x)) : Math.Exp(x) / (1.0 + Math.Exp(x));
        private static double InvSigmoid(double p) { double c = Math.Clamp(p, 1e-4, 1.0 - 1e-4); return Math.Log(c / (1.0 - c)); }
        private static long PackSepKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        private static bool AabbOverlaps(Vec3d a0, Vec3d a1, Vec3d b0, Vec3d b1, double p) => a0.X - p <= b1.X && a1.X + p >= b0.X && a0.Y - p <= b1.Y && a1.Y + p >= b0.Y && a0.Z - p <= b1.Z && a1.Z + p >= b0.Z;
        private sealed record EdgeData(int Id, int StartNodeId, int EndNodeId, double FlowWeight, double StartRadiusMm, double EndRadiusMm, double RNom, double WallNom,
            double LInit, double TargetLengthMm, double LMinTaper, bool HasBalanceTarget, Vector3 InletPortTan, Vector3 OutletPortTan,
            double H0Min, double H0Max, double H1Min, double H1Max, double StartSign, double EndSign, int KFree, int NCtrl, int M,
            int HandleOff, int QOff, int SampleOffset, double[] UQuad, double[] B0, double[] B1, double[] B2, double[] B1H, double[] B2H, float[] RQuad, double[] WQuad, float[] FadeQuad, byte[] PortZone, double MinBendArcThresh, ulong ObsMask, int StartDirOff,
            VascularPortOpening InOpen, VascularPortOpening OutOpen);
        private sealed record JunctionData(int NodeId, bool HasIncoming, int[] OutEdgeIds, double[] OutWeights, double InWeight);
        private readonly struct Vec3d
        {
            public readonly double X, Y, Z; public Vec3d(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static Vec3d From(Vector3 v) => new(v.X, v.Y, v.Z); public Vector3 ToVector3() => new((float)X, (float)Y, (float)Z);
            public double LengthSquared() => X * X + Y * Y + Z * Z; public double Length() => Math.Sqrt(LengthSquared());
            public Vec3d NormalizedOr(Vec3d fb) { double l = Length(); return l > 1e-12 ? this / l : fb; }
            public static double Dot(Vec3d a, Vec3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public static Vec3d Cross(Vec3d a, Vec3d b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
            public static Vec3d Min(Vec3d a, Vec3d b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
            public static Vec3d Max(Vec3d a, Vec3d b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
            public static Vec3d operator +(Vec3d a, Vec3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z); public static Vec3d operator -(Vec3d a, Vec3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static Vec3d operator -(Vec3d a) => new(-a.X, -a.Y, -a.Z); public static Vec3d operator *(double s, Vec3d a) => new(s * a.X, s * a.Y, s * a.Z); public static Vec3d operator /(Vec3d a, double s) => new(a.X / s, a.Y / s, a.Z / s);
        }
    }
}
