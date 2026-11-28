using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Tests
{
    /// <summary>
    /// Test-side builder for general 3D vascular problems (keep-in shapes with surface port sampling, arbitrarily oriented
    /// obstacles) that also records a plain geometric description of every primitive for the 3D gallery plots.
    /// Only public kernel primitives are used, so every scene is a valid "new part without kernel changes".
    /// </summary>
    internal sealed class VascularScene3D
    {
        public string Name { get; }
        public List<Dictionary<string, object>> KeepInDesc { get; } = new();
        public List<Dictionary<string, object>> ObstacleDesc { get; } = new();
        public List<KV.VascularObstacleSpec> Obstacles { get; } = new();
        public List<KV.VascularPort> Inlets { get; } = new();
        public List<KV.VascularPort> Outlets { get; } = new();
        public KV.ISdfKeepIn? KeepIn { get; set; }
        public Shape? KeepInShape { get; set; }
        public Vector3 Up { get; set; } = Vector3.UnitZ;
        public Func<float, float> Wall { get; set; } = DefaultWall;

        public VascularScene3D(string name) => Name = name;

        public static float DefaultWall(float r) => Math.Clamp(1.8f + 0.25f * MathF.Max(0f, r - 1.8f), 1.8f, 3.5f);

        public KV.VascularProblemSpec ToSpec(KV.CrossSectionProfile profile, Vector3? buildDirection = null) => new(
            Name: Name,
            Inlets: Inlets.ToArray(),
            Outlets: Outlets.ToArray(),
            KeepIn: KeepIn ?? throw new InvalidOperationException("scene has no keep-in"),
            Obstacles: Obstacles.ToArray(),
            CostModifiers: Array.Empty<KV.ISdfCostModifier>(),
            CrossSection: KV.CrossSectionSpec.Create(profile, buildDirection ?? Up, aspect: 1.0f),
            WallThicknessEvaluator: Wall,
            Limits: KV.VascularHardLimits.Default,
            RoutingUpAxis: Up);

        // ---------------- keep-in shapes ----------------

        internal abstract class Shape
        {
            public abstract KV.ISdfKeepIn Sdf { get; }
            public abstract string Kind { get; }
            /// <summary>Random surface point with inward unit normal whose flat/curved neighbourhood of radius <paramref name="margin"/> is regular (no edge).</summary>
            public abstract (Vector3 Pos, Vector3 InwardNormal)? Sample(Random rng, float margin);
        }

        internal sealed class BoxShape : Shape
        {
            public KV.OrientedBoxKeepIn Box { get; }
            public BoxShape(KV.OrientedBoxKeepIn box) => Box = box;
            public override KV.ISdfKeepIn Sdf => Box;
            public override string Kind => "Box";

            public override (Vector3, Vector3)? Sample(Random rng, float margin) => SampleBoxFace(Box, rng, margin);
        }

        internal sealed class LShape : Shape
        {
            public KV.OrientedBoxKeepIn A { get; }
            public KV.OrientedBoxKeepIn B { get; }
            public KV.UnionKeepInSdf Union { get; }
            public LShape(KV.OrientedBoxKeepIn a, KV.OrientedBoxKeepIn b) { A = a; B = b; Union = new KV.UnionKeepInSdf(new KV.ISdfKeepIn[] { a, b }); }
            public override KV.ISdfKeepIn Sdf => Union;
            public override string Kind => "LShape";

            public override (Vector3, Vector3)? Sample(Random rng, float margin)
            {
                float areaA = BoxArea(A.HalfExtents), areaB = BoxArea(B.HalfExtents);
                var s = SampleBoxFace(rng.NextDouble() * (areaA + areaB) < areaA ? A : B, rng, margin);
                if (s is not { } v) return null;
                var (p, n) = v;
                if (MathF.Abs(Union.EvaluateDistanceAndGradient(p, out _)) > 1e-3f) return null;             // seam inside the union
                if (Union.EvaluateDistanceAndGradient(p + margin * n, out _) < 0.98f * margin) return null;   // near a re-entrant face
                Vector3 t1 = Vector3.Normalize(Vector3.Cross(n, MathF.Abs(n.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY)), t2 = Vector3.Cross(n, t1);
                foreach (Vector3 t in new[] { t1, -t1, t2, -t2 })
                    if (MathF.Abs(Union.EvaluateDistanceAndGradient(p + margin * t, out _)) > 1e-3f) return null;
                return (p, n);
            }
        }

        /// <summary>Exact non-convex prism (extruded polygon), e.g. an L footprint.</summary>
        internal sealed class PrismShape : Shape
        {
            public KV.ExtrudedPolygonKeepIn Prism { get; }
            private readonly double[] _edgeArea;
            private readonly double _sideArea, _capArea;
            public PrismShape(KV.ExtrudedPolygonKeepIn prism)
            {
                Prism = prism;
                var poly = prism.Polygon;
                float h = prism.WMax - prism.WMin;
                _edgeArea = new double[poly.Count];
                double area2 = 0;
                for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
                {
                    _edgeArea[i] = Vector2.Distance(poly[j], poly[i]) * h;
                    area2 += (double)poly[j].X * poly[i].Y - (double)poly[i].X * poly[j].Y;
                }
                _sideArea = _edgeArea.Sum();
                _capArea = Math.Abs(area2);   // both caps
            }
            public override KV.ISdfKeepIn Sdf => Prism;
            public override string Kind => "LShape";

            public override (Vector3, Vector3)? Sample(Random rng, float margin)
            {
                var poly = Prism.Polygon;
                Vector3 local, n;
                double u = rng.NextDouble() * (_sideArea + _capArea);
                if (u < _sideArea)
                {
                    int i = 0;
                    for (double acc = _edgeArea[0]; acc < u && i < poly.Count - 1; acc += _edgeArea[++i]) { }
                    Vector2 a = poly[(i + poly.Count - 1) % poly.Count], b = poly[i];
                    Vector2 q = Vector2.Lerp(a, b, (float)rng.NextDouble());
                    float w = Prism.WMin + (float)rng.NextDouble() * (Prism.WMax - Prism.WMin);
                    local = new Vector3(q.X, q.Y, w);
                    Vector2 e = Vector2.Normalize(b - a);
                    n = Prism.Frame.ToWorld(new Vector3(-e.Y, e.X, 0f));   // one of the two edge normals; oriented below
                    Vector3 pw = Prism.Origin + Prism.Frame.ToWorld(local);
                    if (Prism.EvaluateDistanceAndGradient(pw + 0.01f * n, out _) < Prism.EvaluateDistanceAndGradient(pw - 0.01f * n, out _)) n = -n;
                }
                else
                {
                    Vector2 lo = new(float.MaxValue), hi = new(float.MinValue);
                    foreach (Vector2 q in poly) { lo = Vector2.Min(lo, q); hi = Vector2.Max(hi, q); }
                    var q2 = lo + new Vector2((float)rng.NextDouble(), (float)rng.NextDouble()) * (hi - lo);
                    bool low = rng.Next(2) == 0;
                    local = new Vector3(q2.X, q2.Y, low ? Prism.WMin : Prism.WMax);
                    n = low ? Prism.Frame.W : -Prism.Frame.W;
                }
                Vector3 p = Prism.Origin + Prism.Frame.ToWorld(local);
                if (MathF.Abs(Prism.EvaluateDistanceAndGradient(p, out _)) > 1e-3f) return null;        // cap sample outside the footprint
                if (Prism.EvaluateDistanceAndGradient(p + margin * n, out _) < 0.98f * margin) return null; // near another face
                Vector3 t1 = Vector3.Normalize(Vector3.Cross(n, MathF.Abs(n.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY)), t2 = Vector3.Cross(n, t1);
                foreach (Vector3 t in new[] { t1, -t1, t2, -t2 })
                    if (MathF.Abs(Prism.EvaluateDistanceAndGradient(p + margin * t, out _)) > 1e-3f) return null;
                return (p, n);
            }
        }

        internal sealed class CylinderShape : Shape
        {
            public Vector3 Center { get; }
            public KV.VascularFrame3 Frame { get; }
            public float Radius { get; }
            public float HalfLength { get; }
            public KV.AnnularRingKeepIn Ring { get; }
            public CylinderShape(Vector3 c, KV.VascularFrame3 f, float r, float halfLen)
            {
                Center = c; Frame = f; Radius = r; HalfLength = halfLen;
                Ring = new KV.AnnularRingKeepIn(0f, r, -halfLen, halfLen, c, f.U);
            }
            public override KV.ISdfKeepIn Sdf => Ring;
            public override string Kind => "Cylinder";

            public override (Vector3, Vector3)? Sample(Random rng, float margin)
            {
                double capArea = 2.0 * Math.PI * Radius * Radius, mantle = 2.0 * Math.PI * Radius * 2.0 * HalfLength;
                float psi = (float)(rng.NextDouble() * 2.0 * Math.PI);
                Vector3 radial = MathF.Cos(psi) * Frame.V + MathF.Sin(psi) * Frame.W;
                if (rng.NextDouble() * (capArea + mantle) < capArea)
                {
                    float rho = (Radius - margin) * MathF.Sqrt((float)rng.NextDouble());
                    if (Radius - margin <= 0f) return null;
                    float side = rng.Next(2) == 0 ? -1f : 1f;
                    return (Center + side * HalfLength * Frame.U + rho * radial, -side * Frame.U);
                }
                if (HalfLength - margin <= 0f || margin > 0.7f * Radius) return null;
                float x = -HalfLength + margin + (float)rng.NextDouble() * 2f * (HalfLength - margin);
                return (Center + x * Frame.U + Radius * radial, -radial);
            }
        }

        internal sealed class SphereShape : Shape
        {
            public KV.SphereKeepIn Sphere { get; }
            public SphereShape(KV.SphereKeepIn s) => Sphere = s;
            public override KV.ISdfKeepIn Sdf => Sphere;
            public override string Kind => "Sphere";

            public override (Vector3, Vector3)? Sample(Random rng, float margin)
            {
                Vector3 d = RandomUnit(rng);
                return (Sphere.Center + Sphere.OuterRadiusMm * d, -d);
            }
        }

        private static float BoxArea(Vector3 h) => 8f * (h.X * h.Y + h.Y * h.Z + h.X * h.Z);

        private static (Vector3, Vector3)? SampleBoxFace(KV.OrientedBoxKeepIn box, Random rng, float margin)
        {
            Vector3 h = box.HalfExtents;
            float ax = h.Y * h.Z, ay = h.X * h.Z, az = h.X * h.Y, u = (float)rng.NextDouble() * (ax + ay + az);
            int axis = u < ax ? 0 : u < ax + ay ? 1 : 2;
            float side = rng.Next(2) == 0 ? -1f : 1f;
            float[] hh = { h.X, h.Y, h.Z }, loc = new float[3];
            for (int a = 0; a < 3; a++)
            {
                if (a == axis) { loc[a] = side * hh[a]; continue; }
                if (hh[a] - margin <= 0f) return null;
                loc[a] = -hh[a] + margin + (float)rng.NextDouble() * 2f * (hh[a] - margin);
            }
            Vector3 nLocal = axis == 0 ? new Vector3(side, 0, 0) : axis == 1 ? new Vector3(0, side, 0) : new Vector3(0, 0, side);
            return (box.Center + box.Frame.ToWorld(new Vector3(loc[0], loc[1], loc[2])), -box.Frame.ToWorld(nLocal));
        }

        // ---------------- keep-in / obstacle factories (with plot descriptors) ----------------

        public BoxShape SetBox(Vector3 center, Vector3 half, KV.VascularFrame3 frame)
        {
            var b = new KV.OrientedBoxKeepIn(center, half, frame);
            KeepInDesc.Add(BoxDesc("box", center, half, frame));
            var s = new BoxShape(b);
            KeepIn = b; KeepInShape = s;
            return s;
        }

        public LShape SetL(KV.OrientedBoxKeepIn a, KV.OrientedBoxKeepIn b)
        {
            KeepInDesc.Add(BoxDesc("box", a.Center, a.HalfExtents, a.Frame));
            KeepInDesc.Add(BoxDesc("box", b.Center, b.HalfExtents, b.Frame));
            var s = new LShape(a, b);
            KeepIn = s.Union; KeepInShape = s;
            return s;
        }

        public PrismShape SetPrism(Vector3 origin, KV.VascularFrame3 frame, IReadOnlyList<Vector2> polygon, float wMin, float wMax)
        {
            var prism = new KV.ExtrudedPolygonKeepIn(origin, frame, polygon, wMin, wMax);
            float[][] Ring(float w) => polygon.Select(q => V(origin + frame.ToWorld(new Vector3(q.X, q.Y, w)))).ToArray();
            KeepInDesc.Add(new() { ["kind"] = "prism", ["bottom"] = Ring(wMin), ["top"] = Ring(wMax) });
            var s = new PrismShape(prism);
            KeepIn = prism; KeepInShape = s;
            return s;
        }

        public CylinderShape SetCylinder(Vector3 center, KV.VascularFrame3 frame, float radius, float halfLength)
        {
            var s = new CylinderShape(center, frame, radius, halfLength);
            KeepInDesc.Add(new() { ["kind"] = "cylinder", ["a"] = V(center - halfLength * frame.U), ["b"] = V(center + halfLength * frame.U), ["r"] = radius });
            KeepIn = s.Ring; KeepInShape = s;
            return s;
        }

        public SphereShape SetSphere(Vector3 center, float outerR, float innerR = 0f)
        {
            var s = new SphereShape(new KV.SphereKeepIn(center, outerR, innerR));
            KeepInDesc.Add(new() { ["kind"] = "sphere", ["c"] = V(center), ["r"] = outerR });
            if (innerR > 0f) KeepInDesc.Add(new() { ["kind"] = "sphere", ["c"] = V(center), ["r"] = innerR, ["inner"] = true });
            KeepIn = s.Sphere; KeepInShape = s;
            return s;
        }

        public void AddCapsule(string name, Vector3 a, Vector3 b, float r, float clearance)
        {
            Obstacles.Add(new KV.VascularObstacleSpec(name, new KV.CapsuleObstacleSdf(a, b, r), clearance));
            ObstacleDesc.Add(new() { ["kind"] = "capsule", ["a"] = V(a), ["b"] = V(b), ["r"] = r });
        }

        public void AddCylinder(string name, Vector3 a, Vector3 b, float r, float clearance)
        {
            Obstacles.Add(new KV.VascularObstacleSpec(name, new KV.CylinderObstacleSdf(a, b, r), clearance));
            ObstacleDesc.Add(new() { ["kind"] = "cylinder", ["a"] = V(a), ["b"] = V(b), ["r"] = r });
        }

        public void AddBox(string name, Vector3 c, Vector3 half, KV.VascularFrame3 f, float clearance)
        {
            Obstacles.Add(new KV.VascularObstacleSpec(name, new KV.OrientedBoxObstacleSdf(c, half, f), clearance));
            ObstacleDesc.Add(BoxDesc("box", c, half, f));
        }

        public void AddSphere(string name, Vector3 c, float r, float clearance)
        {
            Obstacles.Add(new KV.VascularObstacleSpec(name, new KV.SphereObstacleSdf(c, r), clearance));
            ObstacleDesc.Add(new() { ["kind"] = "sphere", ["c"] = V(c), ["r"] = r });
        }

        private static Dictionary<string, object> BoxDesc(string kind, Vector3 c, Vector3 half, KV.VascularFrame3 f) =>
            new() { ["kind"] = kind, ["c"] = V(c), ["h"] = V(half), ["u"] = V(f.U), ["v"] = V(f.V), ["w"] = V(f.W) };

        public static float[] V(Vector3 v) => new[] { R3(v.X), R3(v.Y), R3(v.Z) };
        private static float R3(float x) => MathF.Round(x, 3);

        public static Vector3 RandomUnit(Random rng)
        {
            while (true)
            {
                var v = new Vector3((float)(2 * rng.NextDouble() - 1), (float)(2 * rng.NextDouble() - 1), (float)(2 * rng.NextDouble() - 1));
                float l = v.LengthSquared();
                if (l > 1e-4f && l <= 1f) return v / MathF.Sqrt(l);
            }
        }

        public static KV.VascularFrame3 RandomFrame(Random rng) => new(RandomUnit(rng), RandomUnit(rng));

        /// <summary>Rotates unit <paramref name="n"/> by <paramref name="angleDeg"/> towards a random perpendicular direction.</summary>
        public static Vector3 Tilt(Vector3 n, float angleDeg, Random rng)
        {
            if (angleDeg <= 0f) return n;
            Vector3 t = Vector3.Cross(n, RandomUnit(rng));
            if (t.LengthSquared() < 1e-6f) t = Vector3.Cross(n, MathF.Abs(n.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY);
            t = Vector3.Normalize(t);
            float a = angleDeg * MathF.PI / 180f;
            return Vector3.Normalize(MathF.Cos(a) * n + MathF.Sin(a) * t);
        }

        /// <summary>Writes the plot description (keep-in, obstacles, ports) next to a gallery item.</summary>
        public static void WriteSceneJson(string path, KV.VascularProblemSpec spec, VascularScene3D? scene)
        {
            var obj = new Dictionary<string, object>
            {
                ["name"] = spec.Name,
                ["up"] = V(spec.RoutingUpAxis),
                ["keepIn"] = scene?.KeepInDesc ?? new List<Dictionary<string, object>>(),
                ["obstacles"] = scene?.ObstacleDesc ?? new List<Dictionary<string, object>>(),
                ["inlets"] = spec.Inlets.Select(p => new { pos = V(p.Position), tan = V(p.InwardTangent), r = p.RadiusMm }).ToArray(),
                ["outlets"] = spec.Outlets.Select(p => new { pos = V(p.Position), tan = V(p.InwardTangent), r = p.RadiusMm }).ToArray()
            };
            File.WriteAllText(path, JsonSerializer.Serialize(obj));
        }

        public static string F(double v) => v.ToString("G6", CultureInfo.InvariantCulture);
    }
}
