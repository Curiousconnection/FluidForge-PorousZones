using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Axis-aligned 3D bounding box for vascular keep-in envelopes and spatial queries.
    /// </summary>
    public readonly record struct VascularBounds3(Vector3 Min, Vector3 Max)
    {
        public Vector3 Size => Max - Min;
        public float DiagonalLength => Size.Length();
        public Vector3 Center => 0.5f * (Min + Max);

        public VascularBounds3 Expand(float pad)
        {
            Vector3 delta = new(pad, pad, pad);
            return new VascularBounds3(Min - delta, Max + delta);
        }

        public bool Contains(Vector3 p)
            => p.X >= Min.X && p.X <= Max.X
            && p.Y >= Min.Y && p.Y <= Max.Y
            && p.Z >= Min.Z && p.Z <= Max.Z;

        public VascularBounds3 Intersect(VascularBounds3 other)
        {
            Vector3 lo = Vector3.Max(Min, other.Min);
            Vector3 hi = Vector3.Min(Max, other.Max);
            hi = Vector3.Max(lo, hi);
            return new VascularBounds3(lo, hi);
        }
    }

    /// <summary>
    /// Uniform keep-in signed distance interface:
    /// <c>&gt; 0</c> indicates admissible free space inside the envelope;
    /// <c>inwardGrad</c> is a unit vector pointing in the direction of increasing clearance.
    /// </summary>
    public interface ISdfKeepIn
    {
        VascularBounds3 Bounds { get; }
        float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad);
    }

    /// <summary>
    /// Uniform obstacle signed distance interface:
    /// <c>&gt; 0</c> indicates free space outside the obstacle;
    /// <c>outwardGrad</c> is a unit vector pointing in the direction of increasing clearance.
    /// </summary>
    public interface ISdfObstacle
    {
        float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad);
    }

    /// <summary>
    /// Optional soft 3D routing cost modifier evaluated by geodesic fields.
    /// Must return a non-negative multiplier (<c>0</c> = neutral).
    /// </summary>
    public interface ISdfCostModifier
    {
        float EvaluateCostMultiplier(Vector3 pos);
    }

    /// <summary>
    /// Axis-aligned 3D box keep-in envelope.
    /// </summary>
    public sealed class AxisAlignedBoxKeepIn : ISdfKeepIn
    {
        public VascularBounds3 Bounds { get; }

        public AxisAlignedBoxKeepIn(Vector3 min, Vector3 max)
            : this(new VascularBounds3(Vector3.Min(min, max), Vector3.Max(min, max)))
        {
        }

        public AxisAlignedBoxKeepIn(VascularBounds3 bounds)
        {
            Bounds = bounds;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float dxLo = pos.X - Bounds.Min.X;
            float dxHi = Bounds.Max.X - pos.X;
            float dyLo = pos.Y - Bounds.Min.Y;
            float dyHi = Bounds.Max.Y - pos.Y;
            float dzLo = pos.Z - Bounds.Min.Z;
            float dzHi = Bounds.Max.Z - pos.Z;

            float dx = MathF.Min(dxLo, dxHi);
            float dy = MathF.Min(dyLo, dyHi);
            float dz = MathF.Min(dzLo, dzHi);

            if (dx >= 0f && dy >= 0f && dz >= 0f)
            {
                if (dx <= dy && dx <= dz)
                {
                    inwardGrad = dxLo <= dxHi ? Vector3.UnitX : -Vector3.UnitX;
                    return dx;
                }
                if (dy <= dz)
                {
                    inwardGrad = dyLo <= dyHi ? Vector3.UnitY : -Vector3.UnitY;
                    return dy;
                }
                inwardGrad = dzLo <= dzHi ? Vector3.UnitZ : -Vector3.UnitZ;
                return dz;
            }

            Vector3 clamped = Vector3.Clamp(pos, Bounds.Min, Bounds.Max);
            Vector3 toInside = clamped - pos;
            float dist = toInside.Length();
            inwardGrad = dist > 1e-6f ? toInside / dist : Vector3.UnitZ;
            return -dist;
        }
    }

    /// <summary>
    /// General 3D annular ring keep-in envelope defined by center, axis, radial bounds, and axial bounds,
    /// with optional local exemption predicates (e.g. port corridors or landing funnels).
    /// <c>minInnerRadiusMm = 0</c> gives a solid finite cylinder. Exact Euclidean distance inside and outside
    /// (the hollow core makes the annulus non-convex); exemption predicates replace the distance by a constant
    /// (no longer a distance field there, by design of the caller).
    /// </summary>
    public sealed class AnnularRingKeepIn : ISdfKeepIn
    {
        private readonly Vector3 _center;
        private readonly Vector3 _axis;
        private readonly float _minInnerR;
        private readonly float _maxOuterR;
        private readonly float _minAxial;
        private readonly float _maxAxial;
        private readonly Func<Vector3, bool>? _outerRadiusExempt;
        private readonly Func<Vector3, bool>? _minAxialExempt;
        private readonly float _exemptMinAxial;

        public VascularBounds3 Bounds { get; }

        public AnnularRingKeepIn(
            float minInnerRadiusMm,
            float maxOuterRadiusMm,
            float minAxialMm,
            float maxAxialMm,
            Vector3? center = null,
            Vector3? axis = null,
            Func<Vector3, bool>? outerRadiusExempt = null,
            Func<Vector3, bool>? minAxialExempt = null,
            float exemptMinAxialMm = 0f)
        {
            _center = center ?? Vector3.Zero;
            _axis = axis is { } a && a.LengthSquared() > 1e-8f ? Vector3.Normalize(a) : Vector3.UnitZ;
            _minInnerR = MathF.Max(0f, minInnerRadiusMm);
            _maxOuterR = MathF.Max(_minInnerR, maxOuterRadiusMm);
            _minAxial = MathF.Min(minAxialMm, maxAxialMm);
            _maxAxial = MathF.Max(minAxialMm, maxAxialMm);
            _outerRadiusExempt = outerRadiusExempt;
            _minAxialExempt = minAxialExempt;
            _exemptMinAxial = exemptMinAxialMm;

            float effMinA = minAxialExempt != null ? MathF.Min(_minAxial, _exemptMinAxial) : _minAxial;
            Vector3 p0 = _center + effMinA * _axis;
            Vector3 p1 = _center + _maxAxial * _axis;
            Vector3 radialExtent = new(
                _maxOuterR * MathF.Sqrt(MathF.Max(0f, 1f - _axis.X * _axis.X)),
                _maxOuterR * MathF.Sqrt(MathF.Max(0f, 1f - _axis.Y * _axis.Y)),
                _maxOuterR * MathF.Sqrt(MathF.Max(0f, 1f - _axis.Z * _axis.Z)));
            Bounds = new VascularBounds3(
                Vector3.Min(p0, p1) - radialExtent,
                Vector3.Max(p0, p1) + radialExtent);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            Vector3 rel = pos - _center;
            float axialCoord = Vector3.Dot(rel, _axis);
            Vector3 radialVec = rel - axialCoord * _axis;
            float r = radialVec.Length();

            Vector3 radialUnit;
            if (r > 1e-6f)
            {
                radialUnit = radialVec / r;
            }
            else
            {
                Vector3 refAxis = MathF.Abs(_axis.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
                radialUnit = Vector3.Normalize(Vector3.Cross(_axis, refAxis));
            }

            // Inner radius 0 = solid cylinder: the axis is not a wall (an inner distance r would make it one).
            float dIn = _minInnerR > 0f ? r - _minInnerR : float.MaxValue;
            bool outerExempt = _outerRadiusExempt != null && _outerRadiusExempt(pos);
            float dOut = outerExempt ? 100.0f : _maxOuterR - r;
            float dR;
            Vector3 gR;
            if (dIn <= dOut)
            {
                dR = dIn;
                gR = radialUnit;
            }
            else
            {
                dR = dOut;
                gR = -radialUnit;
            }

            float effMinAxial = _minAxialExempt != null && _minAxialExempt(pos)
                ? _exemptMinAxial
                : _minAxial;
            float dLow = axialCoord - effMinAxial;
            float dHigh = _maxAxial - axialCoord;
            float dA;
            Vector3 gA;
            if (dLow <= dHigh)
            {
                dA = dLow;
                gA = _axis;
            }
            else
            {
                dA = dHigh;
                gA = -_axis;
            }

            if (dR < 0f && dA < 0f)
            {
                Vector3 combined = -dR * gR + -dA * gA;
                float len = combined.Length();
                inwardGrad = len > 1e-6f ? combined / len : gR;
                return -MathF.Sqrt(dR * dR + dA * dA);
            }

            if (dR <= dA)
            {
                inwardGrad = gR;
                return dR;
            }

            inwardGrad = gA;
            return dA;
        }
    }

    /// <summary>
    /// General 3D finite cylinder obstacle with flat end-caps along the segment <c>[start, end]</c>.
    /// </summary>
    public sealed class CylinderObstacleSdf : ISdfObstacle
    {
        private readonly Vector3 _start;
        private readonly Vector3 _axis;
        private readonly float _length;
        private readonly float _radius;

        public CylinderObstacleSdf(Vector3 start, Vector3 end, float radiusMm)
        {
            _start = start;
            Vector3 ab = end - start;
            _length = ab.Length();
            _axis = _length > 1e-6f ? ab / _length : Vector3.UnitZ;
            _radius = MathF.Max(0f, radiusMm);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            Vector3 rel = pos - _start;
            float h = Vector3.Dot(rel, _axis);
            Vector3 perp = rel - h * _axis;
            float r = perp.Length();

            Vector3 radialUnit;
            if (r > 1e-6f)
            {
                radialUnit = perp / r;
            }
            else
            {
                Vector3 refAxis = MathF.Abs(_axis.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
                radialUnit = Vector3.Normalize(Vector3.Cross(_axis, refAxis));
            }

            float dRad = r - _radius;
            float dLow = -h;
            float dHigh = h - _length;
            float dAx = MathF.Max(dLow, dHigh);
            Vector3 axialOut = dHigh >= dLow ? _axis : -_axis;

            if (dRad > 0f && dAx > 0f)
            {
                Vector3 v = dRad * radialUnit + dAx * axialOut;
                float dist = v.Length();
                outwardGrad = dist > 1e-6f ? v / dist : radialUnit;
                return dist;
            }

            if (dRad >= dAx)
            {
                outwardGrad = radialUnit;
                return dRad;
            }

            outwardGrad = axialOut;
            return dAx;
        }
    }

    /// <summary>
    /// General 3D capsule obstacle with hemispherical end-caps along the segment <c>[start, end]</c>.
    /// </summary>
    public sealed class CapsuleObstacleSdf : ISdfObstacle
    {
        private readonly Vector3 _start;
        private readonly Vector3 _end;
        private readonly float _radius;

        public CapsuleObstacleSdf(Vector3 start, Vector3 end, float radiusMm)
        {
            _start = start;
            _end = end;
            _radius = MathF.Max(0f, radiusMm);
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            Vector3 ab = _end - _start;
            float abSq = ab.LengthSquared();
            float t = abSq > 1e-8f ? Math.Clamp(Vector3.Dot(pos - _start, ab) / abSq, 0f, 1f) : 0f;
            Vector3 closest = _start + t * ab;
            Vector3 diff = pos - closest;
            float dist = diff.Length();
            if (dist > 1e-6f)
            {
                outwardGrad = diff / dist;
                return dist - _radius;
            }

            Vector3 axis = abSq > 1e-8f ? Vector3.Normalize(ab) : Vector3.UnitZ;
            Vector3 refAxis = MathF.Abs(axis.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
            outwardGrad = Vector3.Normalize(Vector3.Cross(axis, refAxis));
            return -_radius;
        }
    }

    /// <summary>
    /// Planar half-space obstacle where free space satisfies <c>dot(pos - planePoint, outwardNormal) &gt; 0</c>,
    /// with an optional local exemption predicate.
    /// </summary>
    public sealed class HalfSpaceObstacleSdf : ISdfObstacle
    {
        private readonly Vector3 _planePoint;
        private readonly Vector3 _outwardNormal;
        private readonly Func<Vector3, bool>? _exemptRegion;

        public HalfSpaceObstacleSdf(
            Vector3 planePoint,
            Vector3 outwardNormal,
            Func<Vector3, bool>? exemptRegion = null)
        {
            _planePoint = planePoint;
            _outwardNormal = outwardNormal.LengthSquared() > 1e-8f
                ? Vector3.Normalize(outwardNormal)
                : Vector3.UnitX;
            _exemptRegion = exemptRegion;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            outwardGrad = _outwardNormal;
            if (_exemptRegion != null && _exemptRegion(pos))
                return 100.0f;

            return Vector3.Dot(pos - _planePoint, _outwardNormal);
        }
    }

    /// <summary>
    /// Intersection of multiple <see cref="ISdfKeepIn"/> envelopes.
    /// </summary>
    public sealed class CompositeKeepInSdf : ISdfKeepIn
    {
        private readonly ISdfKeepIn[] _children;

        public VascularBounds3 Bounds { get; }

        public CompositeKeepInSdf(IReadOnlyList<ISdfKeepIn> children)
        {
            ArgumentNullException.ThrowIfNull(children);
            if (children.Count == 0)
                throw new ArgumentException("CompositeKeepInSdf requires at least one child keep-in.", nameof(children));

            _children = new ISdfKeepIn[children.Count];
            VascularBounds3 bounds = children[0].Bounds;
            for (int i = 0; i < children.Count; i++)
            {
                _children[i] = children[i];
                if (i > 0)
                    bounds = bounds.Intersect(children[i].Bounds);
            }
            Bounds = bounds;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float minDist = float.MaxValue;
            Vector3 minGrad = Vector3.UnitZ;
            Vector3 negCombined = Vector3.Zero;
            float negSumSq = 0f;
            int negCount = 0;

            for (int i = 0; i < _children.Length; i++)
            {
                float d = _children[i].EvaluateDistanceAndGradient(pos, out Vector3 g);
                if (d < minDist)
                {
                    minDist = d;
                    minGrad = g;
                }
                if (d < 0f)
                {
                    negCount++;
                    negSumSq += d * d;
                    negCombined += -d * g;
                }
            }

            if (negCount > 1)
            {
                float len = negCombined.Length();
                inwardGrad = len > 1e-6f ? negCombined / len : minGrad;
                return -MathF.Sqrt(negSumSq);
            }

            inwardGrad = minGrad;
            return minDist;
        }
    }

    /// <summary>
    /// Smooth planar soft-barrier cost modifier for steering geodesic routing without hard walls.
    /// </summary>
    public sealed class SoftBarrierPlaneCostModifier : ISdfCostModifier
    {
        private readonly Vector3 _planePoint;
        private readonly Vector3 _planeNormal;
        private readonly float _halfWidthMm;
        private readonly float _penaltyWeight;
        private readonly Func<Vector3, bool>? _activeRegion;

        public SoftBarrierPlaneCostModifier(
            Vector3 planePoint,
            Vector3 planeNormal,
            float halfWidthMm,
            float penaltyWeight,
            Func<Vector3, bool>? activeRegion = null)
        {
            _planePoint = planePoint;
            _planeNormal = planeNormal.LengthSquared() > 1e-8f
                ? Vector3.Normalize(planeNormal)
                : Vector3.UnitY;
            _halfWidthMm = MathF.Max(0f, halfWidthMm);
            _penaltyWeight = MathF.Max(0f, penaltyWeight);
            _activeRegion = activeRegion;
        }

        public float EvaluateCostMultiplier(Vector3 pos)
        {
            if (_penaltyWeight <= 0f || _halfWidthMm <= 1e-6f)
                return 0f;

            if (_activeRegion != null && !_activeRegion(pos))
                return 0f;

            float dist = MathF.Abs(Vector3.Dot(pos - _planePoint, _planeNormal));
            if (dist >= _halfWidthMm)
                return 0f;

            float t = 1.0f - dist / _halfWidthMm;
            return _penaltyWeight * t * t;
        }
    }
}
