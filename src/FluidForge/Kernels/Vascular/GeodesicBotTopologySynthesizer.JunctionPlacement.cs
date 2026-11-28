using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>Junction placement of <see cref="GeodesicBotTopologySynthesizer"/>: geodesic Weiszfeld (BOT force balance) with
    /// projection onto the admissible set (clear space, junction footprint, minimum distance to port-terminated neighbours).</summary>
    public sealed partial class GeodesicBotTopologySynthesizer
    {
        private static EdgePathCache[] OptimizeJunctionsWeiszfeld(
            List<MutableNode> nodes, List<MutableEdge> edges, VascularSynthesisOptions options,
            IVascularGeodesicField geodesicField, VascularHardLimits limits, float bias)
        {
            var cache = new EdgePathCache[edges.Count];
            var junctionIds = new List<int>(nodes.Count);
            for (int i = 0; i < nodes.Count; i++)
                if (nodes[i].Kind == VascularNodeKind.Junction) junctionIds.Add(i);
            if (junctionIds.Count == 0) return cache;

            float alpha = Math.Clamp(options.BranchingAlpha, 0.15f, 1.20f);
            float cacheThreshSq = (1.5f * geodesicField.CellSizeMm) * (1.5f * geodesicField.CellSizeMm);

            for (int iter = 0; iter < WeiszfeldIterations; iter++)
            {
                float maxMoveSq = 0f;
                for (int ji = 0; ji < junctionIds.Count; ji++)
                {
                    MutableNode v = nodes[junctionIds[ji]];
                    Vector3 pull = Vector3.Zero;
                    float wSum = 0f;
                    for (int ei = 0; ei < v.IncidentEdgeIds.Count; ei++)
                    {
                        int eId = v.IncidentEdgeIds[ei];
                        MutableEdge e = edges[eId];
                        Vector3 posV = v.AnchorPos;
                        Vector3 posN = nodes[e.StartNodeId == v.Id ? e.EndNodeId : e.StartNodeId].AnchorPos;

                        Vector3 dir;
                        float lenGeo;
                        if (geodesicField.HasClearLineOfSight(posV, posN, 0.0f))
                        {
                            Vector3 diff = posN - posV;
                            lenGeo = diff.Length();
                            dir = lenGeo > 1e-4f ? diff / lenGeo : Vector3.Zero;
                        }
                        else
                        {
                            ref EdgePathCache c = ref cache[eId];
                            Vector3 startPos = nodes[e.StartNodeId].AnchorPos;
                            Vector3 endPos = nodes[e.EndNodeId].AnchorPos;
                            if (iter == 0 || c.Path == null || Vector3.DistanceSquared(startPos, c.LastU) > cacheThreshSq || Vector3.DistanceSquared(endPos, c.LastV) > cacheThreshSq)
                            {
                                c.Path = geodesicField.FindPath(startPos, endPos, e.RequiredClearanceMm, bias);
                                c.Length = PolylineLength(c.Path);
                                c.LastU = startPos; c.LastV = endPos;
                            }
                            lenGeo = c.Length;
                            bool fromStart = e.StartNodeId == v.Id;
                            dir = c.Path != null && c.Path.Count >= 2
                                ? SafeNormalize(fromStart ? c.Path[1] - c.Path[0] : c.Path[^2] - c.Path[^1], SafeNormalize(posN - posV, Vector3.Zero))
                                : SafeNormalize(posN - posV, Vector3.Zero);
                        }

                        float qPow = MathF.Pow(MathF.Max(1e-3f, e.FlowWeight), alpha);
                        float w = qPow / MathF.Max(4.0f, lenGeo);
                        pull += qPow * dir;
                        wSum += w;
                    }
                    if (wSum > 1e-6f)
                    {
                        Vector3 step = 0.55f * (pull / wSum);
                        if (v.ParentEdgeId >= 0)
                        {
                            Vector3 uPar = SafeNormalize(nodes[edges[v.ParentEdgeId].StartNodeId].AnchorPos - v.AnchorPos, Vector3.Zero);
                            foreach (int ceId in v.ChildEdgeIds) { float fd = Vector3.Dot(SafeNormalize(nodes[edges[ceId].EndNodeId].AnchorPos - v.AnchorPos, Vector3.Zero), -uPar); if (fd < -0.25f) step += (4.0f * (-0.25f - fd)) * uPar; }
                        }
                        float stepLen = step.Length();
                        if (stepLen > 8.0f) step *= 8.0f / stepLen;
                        Vector3 nextPos = ProjectJunction(v, v.AnchorPos + step, nodes, edges, limits, geodesicField);
                        float moveSq = Vector3.DistanceSquared(nextPos, v.AnchorPos);
                        if (moveSq > maxMoveSq) maxMoveSq = moveSq;
                        v.AnchorPos = nextPos;
                    }
                }

                for (int a = 0; a < junctionIds.Count; a++)
                {
                    MutableNode na = nodes[junctionIds[a]];
                    for (int b = a + 1; b < junctionIds.Count; b++)
                    {
                        MutableNode nb = nodes[junctionIds[b]];
                        float minSep = 1.45f * (na.RequiredClearanceMm + nb.RequiredClearanceMm) + limits.MinUnbundledGapMm;
                        Vector3 diff = nb.AnchorPos - na.AnchorPos;
                        float dist = diff.Length();
                        if (dist < minSep)
                        {
                            Vector3 pushDir = dist > 1e-4f ? diff / dist : Vector3.UnitZ;
                            float corr = 0.35f * (minSep - dist);
                            na.AnchorPos = geodesicField.ProjectToClearSpace(na.AnchorPos - corr * pushDir, na.RequiredClearanceMm + 2.0f);
                            nb.AnchorPos = geodesicField.ProjectToClearSpace(nb.AnchorPos + corr * pushDir, nb.RequiredClearanceMm + 2.0f);
                        }
                    }
                }
                if (iter >= 6 && maxMoveSq < 0.09f) break; // converged (< 0.3 mm max shift)
            }
            for (int ji = 0; ji < junctionIds.Count; ji++) nodes[junctionIds[ji]].Position = nodes[junctionIds[ji]].AnchorPos;
            return cache;
        }

        /// <summary>
        /// Minimum centre distance between a junction and a port-terminated neighbour: a port is a dead end (a channel can
        /// never pass through it), and the junction needs its full blend zone plus the neighbour's radius before the port.
        /// Without it the BOT Steiner point collapses onto collinear outlets and degenerates into a comb with zero-length stubs.
        /// </summary>
        private static float MinJunctionToPortDistance(MutableNode junction, MutableNode port, VascularHardLimits limits)
        {
            float rMax = MathF.Max(junction.NominalRadiusMm, port.NominalRadiusMm), rMin = MathF.Min(junction.NominalRadiusMm, port.NominalRadiusMm);
            return VascularQualityEvaluator.JunctionBlendRadiusMm(rMax, rMin, limits.MinUnbundledGapMm) + port.NominalRadiusMm;
        }

        /// <summary>
        /// Projects a junction position onto the intersection of its admissible sets (clear space with its own clearance,
        /// and distance >= <see cref="MinJunctionToPortDistance"/> from every port-terminated neighbour) by alternating
        /// projections; each single projection alone can push the point into the other set's violation (e.g. a floor port
        /// pushing the junction through the ceiling of a thin plate).
        /// </summary>
        private static Vector3 ProjectJunction(MutableNode v, Vector3 x, List<MutableNode> nodes, List<MutableEdge> edges,
            VascularHardLimits limits, IVascularGeodesicField field)
        {
            // A junction's footprint is the parent tube plus at least one diverging child radius (not a single tube).
            float rChildMax = 0f;
            foreach (int ce in v.ChildEdgeIds) rChildMax = MathF.Max(rChildMax, edges[ce].NominalRadiusMm);
            float clr = v.RequiredClearanceMm + MathF.Max(2.0f, rChildMax);
            x = field.ProjectToClearSpace(x, clr);
            for (int it = 0; it < 6; it++)
            {
                bool moved = false;
                for (int ei = 0; ei < v.IncidentEdgeIds.Count; ei++)
                {
                    MutableEdge e = edges[v.IncidentEdgeIds[ei]];
                    MutableNode nb = nodes[e.StartNodeId == v.Id ? e.EndNodeId : e.StartNodeId];
                    if (nb.Kind == VascularNodeKind.Junction) continue;
                    float lMin = MinJunctionToPortDistance(v, nb, limits);
                    Vector3 off = x - nb.AnchorPos; float d = off.Length();
                    if (d >= lMin - 0.05f) continue;
                    x = nb.AnchorPos + lMin * (d > 1e-3f ? off / d : SafeNormalize(v.AnchorPos - nb.AnchorPos, Vector3.UnitZ));
                    moved = true;
                }
                if (!moved) break;
                x = field.ProjectToClearSpace(x, clr);
            }
            return x;
        }
    }
}
