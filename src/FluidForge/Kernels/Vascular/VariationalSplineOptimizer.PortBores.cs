using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>Tilted-port handling of the spline optimizer (plan 9.9); see <see cref="VascularPortOpening"/>.</summary>
    public static partial class VariationalSplineOptimizer
    {
        /// <summary>
        /// Tilted port entry zone: the straight tilted bore has exactly zero clearance, so any positive buffer target there is
        /// unreachable and its penalty bends the lead-in into an S that hits the wall further in (measured). The buffer is
        /// therefore fully credited (target = straight bore) and every real violation in the zone is escalated
        /// (<see cref="PortZoneViolationThresholdMm"/> instead of the 0.03 / 0.18 mm residual accepted elsewhere).
        /// </summary>
        private static double PortBufferCredit(double keepMargin) => keepMargin;
        private const double PortZoneViolationThresholdMm = 0.005;

        /// <summary>
        /// Straight port bore of a tilted port: the bore must stay exactly straight until its envelope (outer radius R) has
        /// fully entered the keep-in (<see cref="VascularPortOpening.FullEntryDepth"/>, on a plane <c>R·tanθ</c>; +0.5 mm),
        /// otherwise any curvature towards the wall makes the tube cross the surface outside the port opening. The spline
        /// starts at the bore end. Zero for normal ports (θ &lt; ~1°), so their geometry is unchanged.
        /// </summary>
        private static double[] ComputePortBores(VascularTopologyGraph graph, VascularProblemSpec problem)
        {
            var bore = new double[graph.Nodes.Count];
            if (problem.KeepIn == null) return bore;
            for (int i = 0; i < graph.Nodes.Count; i++)
            {
                VascularGraphNode node = graph.Nodes[i];
                bool isIn = node.Kind == VascularNodeKind.Inlet, isOut = node.Kind == VascularNodeKind.Outlet;
                if (!isIn && !isOut) continue;
                IReadOnlyList<VascularPort> ports = isIn ? problem.Inlets : problem.Outlets;
                if (node.PortIndex < 0 || node.PortIndex >= ports.Count) continue;
                VascularPortOpening open = VascularPortOpening.Create(ports[node.PortIndex], problem.KeepIn);
                if (open.SinTilt < 0.02f || open.CosTilt < 0.5f) continue;
                double r = ports[node.PortIndex].RadiusMm;
                foreach (VascularGraphEdge e in graph.Edges)
                {
                    if (isIn && e.StartNodeId == i) r = Math.Max(r, e.StartRadiusMm);
                    if (isOut && e.EndNodeId == i) r = Math.Max(r, e.EndRadiusMm);
                }
                double outer = r * problem.CrossSection.MaxRadiusFactor + problem.EvaluateWallThickness((float)r);
                bore[i] = open.FullEntryDepth((float)outer) + 0.5;
            }
            return bore;
        }

        /// <summary>Prepends / appends the exactly straight bore segments (port → bore end) to the sampled spline.</summary>
        private static Vector3[] AddStraightPortBores(Vector3[] spline, Vector3 startPort, double boreS, Vector3 endPort, double boreE, double ds)
        {
            var list = new List<Vector3>(spline.Length + 32);
            if (boreS > 0.0) { int nb = Math.Max(2, (int)Math.Ceiling(boreS / ds)); for (int j = 0; j < nb; j++) list.Add(Vector3.Lerp(startPort, spline[0], j / (float)nb)); }
            list.AddRange(spline);
            if (boreE > 0.0) { int nb = Math.Max(2, (int)Math.Ceiling(boreE / ds)); for (int j = 1; j <= nb; j++) list.Add(Vector3.Lerp(spline[^1], endPort, j / (float)nb)); }
            return list.ToArray();
        }
    }
}
