using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Right-handed orthonormal frame (U, V, W = U x V) used by the oriented primitives below.
    /// </summary>
    public readonly struct VascularFrame3
    {
        public Vector3 U { get; }
        public Vector3 V { get; }
        public Vector3 W { get; }

        public VascularFrame3(Vector3 axisU, Vector3 axisV)
        {
            Vector3 u = axisU.LengthSquared() > 1e-12f ? Vector3.Normalize(axisU) : Vector3.UnitX;
            Vector3 v = axisV - Vector3.Dot(axisV, u) * u;
            if (v.LengthSquared() < 1e-10f)
                v = Vector3.Cross(u, MathF.Abs(u.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX);
            v = Vector3.Normalize(v);
            U = u; V = v; W = Vector3.Cross(u, v);
        }

        public static VascularFrame3 Identity => new(Vector3.UnitX, Vector3.UnitY);

        public Vector3 ToLocal(Vector3 world) => new(Vector3.Dot(world, U), Vector3.Dot(world, V), Vector3.Dot(world, W));
        public Vector3 ToWorld(Vector3 local) => local.X * U + local.Y * V + local.Z * W;
    }

    /// <summary>
    /// Oriented (arbitrarily rotated) box keep-in. Exact Euclidean signed distance inside and outside
    /// (gradient is the unit normal of the nearest face inside, the unit vector to the nearest surface point outside).
    /// </summary>
    public sealed class OrientedBoxKeepIn : ISdfKeepIn
    {
        private readonly Vector3 _center, _half;
        private readonly VascularFrame3 _frame;

        public VascularBounds3 Bounds { get; }
        public Vector3 Center => _center;
        public Vector3 HalfExtents => _half;
        public VascularFrame3 Frame => _frame;

        public OrientedBoxKeepIn(Vector3 center, Vector3 halfExtents, VascularFrame3 frame)
        {
            _center = center;
            _half = Vector3.Max(halfExtents, new Vector3(1e-3f));
            _frame = frame;
            Vector3 ext = new(
                MathF.Abs(frame.U.X) * _half.X + MathF.Abs(frame.V.X) * _half.Y + MathF.Abs(frame.W.X) * _half.Z,
                MathF.Abs(frame.U.Y) * _half.X + MathF.Abs(frame.V.Y) * _half.Y + MathF.Abs(frame.W.Y) * _half.Z,
                MathF.Abs(frame.U.Z) * _half.X + MathF.Abs(frame.V.Z) * _half.Y + MathF.Abs(frame.W.Z) * _half.Z);
            Bounds = new VascularBounds3(center - ext, center + ext);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float d = BoxSdf.Evaluate(_frame.ToLocal(pos - _center), _half, out Vector3 gLocal);
            inwardGrad = -_frame.ToWorld(gLocal);
            return -d;
        }
    }

    /// <summary>
    /// Spherical (optionally hollow) keep-in: free space is <c>innerRadius &lt; |p - center| &lt; outerRadius</c>.
    /// Exact Euclidean signed distance; the hollow core makes the domain non-convex.
    /// </summary>
    public sealed class SphereKeepIn : ISdfKeepIn
    {
        private readonly Vector3 _center;
        private readonly float _outerR, _innerR;

        public VascularBounds3 Bounds { get; }
        public Vector3 Center => _center;
        public float OuterRadiusMm => _outerR;
        public float InnerRadiusMm => _innerR;

        public SphereKeepIn(Vector3 center, float outerRadiusMm, float innerRadiusMm = 0f)
        {
            _center = center;
            _outerR = MathF.Max(1e-3f, outerRadiusMm);
            _innerR = Math.Clamp(innerRadiusMm, 0f, 0.999f * _outerR);
            Bounds = new VascularBounds3(center - new Vector3(_outerR), center + new Vector3(_outerR));
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            Vector3 rel = pos - _center;
            float r = rel.Length();
            Vector3 radial = r > 1e-6f ? rel / r : Vector3.UnitZ;
            float dOut = _outerR - r;
            if (_innerR <= 0f) { inwardGrad = -radial; return dOut; }
            float dIn = r - _innerR;
            if (dIn < dOut) { inwardGrad = radial; return dIn; }
            inwardGrad = -radial;
            return dOut;
        }
    }

    /// <summary>
    /// Union of keep-in envelopes (non-convex domains such as L- or T-shapes).
    /// Outside the union the value is the exact distance (<c>-min_i dist_i</c>). Inside it is <c>max_i d_i</c>, a
    /// conservative lower bound of the true clearance (1-Lipschitz, never over-estimates); it is exact except in the
    /// wedge around re-entrant (concave) edges, where it under-estimates by at most a factor of sqrt(2) for 90° corners.
    /// </summary>
    public sealed class UnionKeepInSdf : ISdfKeepIn
    {
        private readonly ISdfKeepIn[] _children;

        public VascularBounds3 Bounds { get; }

        public UnionKeepInSdf(IReadOnlyList<ISdfKeepIn> children)
        {
            ArgumentNullException.ThrowIfNull(children);
            if (children.Count == 0)
                throw new ArgumentException("UnionKeepInSdf requires at least one child keep-in.", nameof(children));
            _children = new ISdfKeepIn[children.Count];
            Vector3 lo = new(float.MaxValue), hi = new(float.MinValue);
            for (int i = 0; i < children.Count; i++)
            {
                _children[i] = children[i];
                lo = Vector3.Min(lo, children[i].Bounds.Min);
                hi = Vector3.Max(hi, children[i].Bounds.Max);
            }
            Bounds = new VascularBounds3(lo, hi);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float best = float.MinValue;
            inwardGrad = Vector3.UnitZ;
            for (int i = 0; i < _children.Length; i++)
            {
                float d = _children[i].EvaluateDistanceAndGradient(pos, out Vector3 g);
                if (d > best) { best = d; inwardGrad = g; }
            }
            return best;
        }
    }

    /// <summary>
    /// Prism keep-in: a simple polygon (any winding, convex or not, e.g. L / T / U footprints) in the frame's U-V plane,
    /// extruded along W from <c>wMin</c> to <c>wMax</c>. Exact Euclidean signed distance inside and outside (interior:
    /// min of the 2D polygon distance and the cap distance; outside corners combine Euclidean), so unlike
    /// <see cref="UnionKeepInSdf"/> it does not under-estimate the clearance at re-entrant edges.
    /// </summary>
    public sealed class ExtrudedPolygonKeepIn : ISdfKeepIn
    {
        private readonly Vector3 _origin;
        private readonly VascularFrame3 _frame;
        private readonly Vector2[] _poly;
        private readonly float _wMin, _wMax;
        private readonly bool _ccw;

        public VascularBounds3 Bounds { get; }
        public Vector3 Origin => _origin;
        public VascularFrame3 Frame => _frame;
        public IReadOnlyList<Vector2> Polygon => _poly;
        public float WMin => _wMin;
        public float WMax => _wMax;

        public ExtrudedPolygonKeepIn(Vector3 origin, VascularFrame3 frame, IReadOnlyList<Vector2> polygon, float wMin, float wMax)
        {
            ArgumentNullException.ThrowIfNull(polygon);
            if (polygon.Count < 3) throw new ArgumentException("ExtrudedPolygonKeepIn needs at least 3 vertices.", nameof(polygon));
            _origin = origin; _frame = frame;
            _poly = new Vector2[polygon.Count];
            for (int i = 0; i < polygon.Count; i++) _poly[i] = polygon[i];
            _wMin = MathF.Min(wMin, wMax); _wMax = MathF.Max(wMin, wMax);
            double area2 = 0.0;
            for (int i = 0, j = _poly.Length - 1; i < _poly.Length; j = i++) area2 += (double)_poly[j].X * _poly[i].Y - (double)_poly[i].X * _poly[j].Y;
            _ccw = area2 > 0.0;
            Vector3 lo = new(float.MaxValue), hi = new(float.MinValue);
            foreach (Vector2 q in _poly)
                foreach (float w in new[] { _wMin, _wMax })
                {
                    Vector3 p = origin + frame.ToWorld(new Vector3(q.X, q.Y, w));
                    lo = Vector3.Min(lo, p); hi = Vector3.Max(hi, p);
                }
            Bounds = new VascularBounds3(lo, hi);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            Vector3 l = _frame.ToLocal(pos - _origin);
            var p = new Vector2(l.X, l.Y);
            float best = float.MaxValue; Vector2 nearest = p, edgeIn = Vector2.UnitX; bool inside = false, onEdgeInterior = false;
            for (int i = 0, j = _poly.Length - 1; i < _poly.Length; j = i++)
            {
                Vector2 a = _poly[j], b = _poly[i], ab = b - a;
                float tRaw = Vector2.Dot(p - a, ab) / MathF.Max(1e-12f, ab.LengthSquared()), t = Math.Clamp(tRaw, 0f, 1f);
                Vector2 q = a + t * ab;
                float d = Vector2.DistanceSquared(p, q);
                if (d < best)
                {
                    best = d; nearest = q; onEdgeInterior = tRaw > 0f && tRaw < 1f;
                    Vector2 e = ab.LengthSquared() > 1e-12f ? Vector2.Normalize(ab) : Vector2.UnitX;
                    edgeIn = _ccw ? new Vector2(-e.Y, e.X) : new Vector2(e.Y, -e.X);   // inward edge normal
                }
                if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < a.X + (p.Y - a.Y) * (b.X - a.X) / (b.Y - a.Y)) inside = !inside;
            }
            float d2 = MathF.Sqrt(best);
            float sR = inside ? d2 : -d2;
            // Towards increasing clearance: the inward edge normal when the nearest point lies inside an edge (exact, also
            // on the boundary itself where p - q vanishes), otherwise the direction from / to the nearest vertex.
            Vector2 gR2 = onEdgeInterior || d2 < 1e-6f ? edgeIn : (inside ? (p - nearest) / d2 : (nearest - p) / d2);
            float dLow = l.Z - _wMin, dHigh = _wMax - l.Z;
            float sA = MathF.Min(dLow, dHigh);
            float gA = dLow <= dHigh ? 1f : -1f;
            Vector3 gRW = _frame.ToWorld(new Vector3(gR2.X, gR2.Y, 0f)), gAW = gA * _frame.W;
            if (sR < 0f && sA < 0f)
            {
                Vector3 c = -sR * gRW - sA * gAW;
                float len = c.Length();
                inwardGrad = len > 1e-9f ? c / len : gRW;
                return -MathF.Sqrt(sR * sR + sA * sA);
            }
            if (sR <= sA) { inwardGrad = gRW; return sR; }
            inwardGrad = gAW;
            return sA;
        }
    }

    /// <summary>
    /// Oriented (arbitrarily rotated) solid box obstacle with exact Euclidean signed distance.
    /// </summary>
    public sealed class OrientedBoxObstacleSdf : ISdfObstacle
    {
        private readonly Vector3 _center, _half;
        private readonly VascularFrame3 _frame;

        public OrientedBoxObstacleSdf(Vector3 center, Vector3 halfExtents, VascularFrame3 frame)
        {
            _center = center;
            _half = Vector3.Max(halfExtents, new Vector3(1e-3f));
            _frame = frame;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            float d = BoxSdf.Evaluate(_frame.ToLocal(pos - _center), _half, out Vector3 gLocal);
            outwardGrad = _frame.ToWorld(gLocal);
            return d;
        }
    }

    /// <summary>Solid sphere obstacle with exact Euclidean signed distance.</summary>
    public sealed class SphereObstacleSdf : ISdfObstacle
    {
        private readonly Vector3 _center;
        private readonly float _radius;

        public SphereObstacleSdf(Vector3 center, float radiusMm)
        {
            _center = center;
            _radius = MathF.Max(0f, radiusMm);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            Vector3 rel = pos - _center;
            float r = rel.Length();
            outwardGrad = r > 1e-6f ? rel / r : Vector3.UnitZ;
            return r - _radius;
        }
    }

    internal static class BoxSdf
    {
        /// <summary>
        /// Exact signed distance of a centred box with half extents <paramref name="half"/> (positive outside) and the
        /// outward unit gradient (nearest-face normal inside, direction from the nearest surface point outside).
        /// </summary>
        public static float Evaluate(Vector3 local, Vector3 half, out Vector3 outwardGrad)
        {
            Vector3 q = Vector3.Abs(local) - half;
            Vector3 sign = new(local.X >= 0f ? 1f : -1f, local.Y >= 0f ? 1f : -1f, local.Z >= 0f ? 1f : -1f);
            if (q.X > 0f || q.Y > 0f || q.Z > 0f)
            {
                Vector3 outside = Vector3.Max(q, Vector3.Zero);
                float len = outside.Length();
                outwardGrad = len > 1e-9f ? sign * outside / len : Vector3.UnitZ;
                return len;
            }
            if (q.X >= q.Y && q.X >= q.Z) { outwardGrad = new Vector3(sign.X, 0f, 0f); return q.X; }
            if (q.Y >= q.Z) { outwardGrad = new Vector3(0f, sign.Y, 0f); return q.Y; }
            outwardGrad = new Vector3(0f, 0f, sign.Z);
            return q.Z;
        }
    }
}
