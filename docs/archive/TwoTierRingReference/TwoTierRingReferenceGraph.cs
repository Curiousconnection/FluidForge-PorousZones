using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using FluidForge.Kernels.Vascular;
using FluidForge.Projects.TwoTierRing;

namespace FluidForge.Projects.TwoTierRingReference
{
    /// <summary>
    /// Conventional counterpart of <c>TwoTierRing</c>: a ring main of constant diameter above all conduits with one constant
    /// Ø 4 mm branch per outlet. Same ports, build space, obstacles and fluid; no optimization, no pre-balancing. With the
    /// cover rib the ring is interrupted there (C shape); the neighbouring take-offs move to the ends of the open ring.
    /// </summary>
    public static class TwoTierRingReferenceGraph
    {
        private const float RingZ = 46f, SidestepDeg = 13f;

        /// <summary>Builds the graph; <paramref name="ringCenterlineRadius"/> and <paramref name="ringRadius"/> in mm.</summary>
        public static VascularTopologyGraph Build(VascularProblemSpec spec, TwoTierRingLayout layout, float ringCenterlineRadius = 46f, float ringRadius = 6.5f)
        {
            ArgumentNullException.ThrowIfNull(spec);
            ArgumentNullException.ThrowIfNull(layout);

            // Smallest angle between the rib and the closed end of the ring main.
            float ribMarginDeg = MathF.Asin((ringRadius + spec.EvaluateWallThickness(ringRadius) + layout.RibClearance + 0.5f * layout.RibThickness + 0.3f)
                / ringCenterlineRadius) * 180f / MathF.PI;

            // One take-off per outlet. Lower take-offs above a conduit step sideways, because their vertical drop would hit it.
            var takeOffs = new List<(float AngleDeg, int Outlet)>();
            for (int k = 0; k < spec.Outlets.Count; k++)
            {
                Vector3 p = spec.Outlets[k].Position;
                float deg = MathF.Atan2(p.Y, p.X) * 180f / MathF.PI;
                if (k < layout.LowerAnglesDeg.Count)
                {
                    bool blocked = layout.Conduits.Any(c => MathF.Abs(AngleDiff(MathF.Atan2(c.Start.Y, c.Start.X) * 180f / MathF.PI, deg)) < 1f);
                    if (blocked) deg += SidestepDeg;
                    else if (MathF.Abs(AngleDiff(180f, deg)) < 1f) deg += 20f;
                }
                float fromRib = AngleDiff(deg, layout.RibAngleDeg);
                if (layout.HasRib && MathF.Abs(fromRib) < ribMarginDeg)
                    deg = layout.RibAngleDeg + (fromRib < 0f ? -ribMarginDeg : ribMarginDeg);
                takeOffs.Add((Wrap(deg), k));
            }

            var nodes = new List<(VascularNodeKind Kind, Vector3 Pos, Vector3 Tangent, int Port)>();
            var edges = new List<(int A, int B, List<Vector3> Pts, float R)>();
            int AddNode(VascularNodeKind kind, Vector3 pos, Vector3 tan, int port)
            {
                nodes.Add((kind, pos, tan, port));
                return nodes.Count - 1;
            }
            Vector3 Ring(float deg) => TwoTierRingLayout.Cylindrical(ringCenterlineRadius, deg, RingZ);

            VascularPort inlet = spec.Inlets[0];
            int inletNode = AddNode(VascularNodeKind.Inlet, inlet.Position, inlet.InwardTangent, 0);
            var ringNodes = new List<(float Deg, int Node)> { (180f, AddNode(VascularNodeKind.Junction, Ring(180f), Vector3.UnitY, -1)) };
            edges.Add((inletNode, ringNodes[0].Node, Hermite(inlet.Position, Ring(180f), inlet.InwardTangent * 75f, new Vector3(12f, 0f, 45f)), inlet.RadiusMm));

            foreach ((float deg, int k) in takeOffs.OrderBy(t => t.AngleDeg))
            {
                int existing = ringNodes.FindIndex(n => MathF.Abs(AngleDiff(n.Deg, deg)) < 0.5f);
                int node = existing >= 0 ? ringNodes[existing].Node : AddNode(VascularNodeKind.Junction, Ring(deg), Vector3.UnitZ, -1);
                if (existing < 0) ringNodes.Add((deg, node));
                VascularPort port = spec.Outlets[k];
                int outlet = AddNode(VascularNodeKind.Outlet, port.Position, -port.InwardTangent, k);
                Vector3 outward = -Vector3.Normalize(port.InwardTangent);
                Vector3 start = Ring(deg);
                List<Vector3> pts;
                if (k < layout.LowerAnglesDeg.Count)
                {
                    Vector3 drop = TwoTierRingLayout.Cylindrical(layout.LowerRadius, deg, 24f);
                    pts = Hermite(start, drop, -Vector3.UnitZ * 18f, -Vector3.UnitZ * 18f);
                    pts.AddRange(Hermite(drop, port.Position, -Vector3.UnitZ * 18f, outward * 18f).Skip(1));
                }
                else
                {
                    pts = Hermite(start, port.Position, TwoTierRingLayout.Radial(deg) * 24f, outward * 24f);
                }
                edges.Add((node, outlet, pts, port.RadiusMm));
            }

            ringNodes.Sort((a, b) => a.Deg.CompareTo(b.Deg));
            for (int i = 0; i < ringNodes.Count; i++)
            {
                (float d0, int n0) = ringNodes[i];
                (float d1, int n1) = ringNodes[(i + 1) % ringNodes.Count];
                float span = Wrap(d1 - d0);
                if (layout.HasRib && Wrap(layout.RibAngleDeg - d0) < span) continue;
                int steps = Math.Max(6, (int)(span * MathF.PI / 180f * ringCenterlineRadius));
                var pts = new List<Vector3>();
                for (int s = 0; s <= steps; s++) pts.Add(Ring(d0 + span * s / steps));
                edges.Add((n0, n1, pts, ringRadius));
            }

            List<List<int>> incident = nodes.Select(_ => new List<int>()).ToList();
            var graphEdges = new List<VascularGraphEdge>(edges.Count);
            for (int e = 0; e < edges.Count; e++)
            {
                (int a, int b, List<Vector3> pts, float r) = edges[e];
                incident[a].Add(e);
                incident[b].Add(e);
                float len = 0f;
                for (int i = 1; i < pts.Count; i++) len += Vector3.Distance(pts[i], pts[i - 1]);
                graphEdges.Add(new VascularGraphEdge(e, a, b, 1f, r, r, len, pts,
                    Enumerable.Repeat(r, pts.Count).ToArray(), Enumerable.Repeat(1f, pts.Count).ToArray()));
            }
            List<VascularGraphNode> graphNodes = nodes.Select((n, i) => new VascularGraphNode(i, n.Kind, n.Pos, Vector3.Normalize(n.Tangent), n.Port,
                n.Kind == VascularNodeKind.Inlet ? spec.Outlets.Count : 1f, incident[i])).ToList();
            return new VascularTopologyGraph(graphNodes, graphEdges, IsTree: layout.HasRib);
        }

        private static float Wrap(float deg) => ((deg % 360f) + 360f) % 360f;

        private static float AngleDiff(float a, float b) => Wrap(a - b + 180f) - 180f;

        private static List<Vector3> Hermite(Vector3 p0, Vector3 p1, Vector3 t0, Vector3 t1)
        {
            int n = Math.Max(12, (int)(Vector3.Distance(p0, p1) / 0.8f));
            var pts = new List<Vector3>(n + 1);
            for (int i = 0; i <= n; i++)
            {
                float u = i / (float)n, u2 = u * u, u3 = u2 * u;
                pts.Add((2f * u3 - 3f * u2 + 1f) * p0 + (u3 - 2f * u2 + u) * t0 + (-2f * u3 + 3f * u2) * p1 + (u3 - u2) * t1);
            }
            return pts;
        }
    }
}
