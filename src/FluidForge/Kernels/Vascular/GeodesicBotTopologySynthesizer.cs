using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Path-A general 3D geodesic Branched Optimal Transport (BOT) topology synthesizer.
    /// Operates in pure Cartesian 3D with zero domain assumptions; supports single- and multi-inlet problems.
    /// </summary>
    public sealed class GeodesicBotTopologySynthesizer : IVascularTopologySynthesizer
    {
        private const float AlphaTopo = 0.68f;
        private const int WeiszfeldIterations = 20;

        private sealed class MutableNode
        {
            public int Id, PortIndex = -1, ParentEdgeId = -1;
            public VascularNodeKind Kind;
            public Vector3 Position, AnchorPos, Tangent;
            public float FlowWeight, NominalRadiusMm, RequiredClearanceMm;
            public readonly List<int> ChildEdgeIds = new(2), IncidentEdgeIds = new(3);
        }

        private sealed class MutableEdge
        {
            public int Id, StartNodeId, EndNodeId;
            public float FlowWeight, NominalRadiusMm, StartRadiusMm, EndRadiusMm, RequiredClearanceMm, TargetLengthMm;
            public Vector3[] Points = Array.Empty<Vector3>();
            public float[] RadiiMm = Array.Empty<float>(), EndCircularFades = Array.Empty<float>();
        }

        private sealed class ClusterItem { public int NodeId; public Vector3 AnchorPos; public float FlowWeight, RootGeoDist, NominalRadiusMm; }
        private readonly record struct PairEval(float Savings, Vector3 MergePos, float MergeRootDist);
        private struct EdgePathCache { public Vector3 LastU, LastV; public IReadOnlyList<Vector3>? Path; public float Length; }

        public VascularTopologyGraph Synthesize(
            VascularProblemSpec problem, VascularSynthesisOptions options, IVascularGeodesicField geodesicField)
        {
            ArgumentNullException.ThrowIfNull(problem);
            ArgumentNullException.ThrowIfNull(geodesicField);
            options ??= VascularSynthesisOptions.Default;

            if (problem.Inlets.Count == 0 || problem.Outlets.Count == 0)
                return new VascularTopologyGraph(Array.Empty<VascularGraphNode>(), Array.Empty<VascularGraphEdge>(), IsTree: true);

            VascularHardLimits limits = problem.Limits ?? VascularHardLimits.Default;
            float murrayExp = MathF.Max(1.5f, options.MurrayExponent);
            float bias = Math.Clamp(options.ObstacleOverpassBias, -1f, 1f);

            var inletAnchors = new Vector3[problem.Inlets.Count];
            for (int i = 0; i < problem.Inlets.Count; i++)
                inletAnchors[i] = ComputePortAnchor(problem.Inlets[i], problem, geodesicField);

            var outletAnchors = new Vector3[problem.Outlets.Count];
            float minOutletOuterR = float.MaxValue;
            for (int k = 0; k < problem.Outlets.Count; k++)
            {
                outletAnchors[k] = ComputePortAnchor(problem.Outlets[k], problem, geodesicField);
                float outer = problem.Outlets[k].RadiusMm + problem.EvaluateWallThickness(problem.Outlets[k].RadiusMm);
                if (outer < minOutletOuterR) minOutletOuterR = outer;
            }
            float baseClearance = MathF.Max(1.5f, minOutletOuterR);

            // Multi-inlet assignment via single multi-source geodesic distance field
            GeodesicDistanceField rootField = geodesicField.ComputeDistanceField(inletAnchors, baseClearance, bias);
            var groups = new List<int>[problem.Inlets.Count];
            for (int i = 0; i < groups.Length; i++) groups[i] = new List<int>();
            for (int k = 0; k < problem.Outlets.Count; k++)
            {
                int srcIdx = rootField.NearestSourceIndex(outletAnchors[k]);
                groups[srcIdx >= 0 && srcIdx < groups.Length ? srcIdx : 0].Add(k);
            }

            var nodes = new List<MutableNode>(problem.Inlets.Count + 2 * problem.Outlets.Count);
            var edges = new List<MutableEdge>(2 * problem.Outlets.Count);

            for (int inIdx = 0; inIdx < problem.Inlets.Count; inIdx++)
                BuildInletGroupTree(inIdx, groups[inIdx], inletAnchors[inIdx], outletAnchors, rootField,
                    baseClearance, murrayExp, bias, problem, options, limits, geodesicField, nodes, edges);

            EdgePathCache[] edgeCache = OptimizeJunctionsWeiszfeld(nodes, edges, options, geodesicField, limits, bias);
            BuildFinalEdgesAndTargets(nodes, edges, options, geodesicField, edgeCache, bias);

            var frozenNodes = new VascularGraphNode[nodes.Count];
            for (int i = 0; i < nodes.Count; i++)
            {
                MutableNode mn = nodes[i];
                frozenNodes[i] = new VascularGraphNode(mn.Id, mn.Kind, mn.Position, mn.Tangent, mn.PortIndex, mn.FlowWeight, mn.IncidentEdgeIds.ToArray());
            }
            var frozenEdges = new VascularGraphEdge[edges.Count];
            for (int i = 0; i < edges.Count; i++)
            {
                MutableEdge me = edges[i];
                frozenEdges[i] = new VascularGraphEdge(me.Id, me.StartNodeId, me.EndNodeId, me.FlowWeight,
                    me.StartRadiusMm, me.EndRadiusMm, me.TargetLengthMm, me.Points, me.RadiiMm, me.EndCircularFades);
            }
            return new VascularTopologyGraph(frozenNodes, frozenEdges, IsTree: problem.Inlets.Count == 1);
        }

        private static void BuildInletGroupTree(
            int inIdx, List<int> assignedOutlets, Vector3 inletAnchor, Vector3[] outletAnchors,
            GeodesicDistanceField rootField, float baseClearance, float murrayExp, float bias,
            VascularProblemSpec problem, VascularSynthesisOptions options, VascularHardLimits limits,
            IVascularGeodesicField geodesicField, List<MutableNode> nodes, List<MutableEdge> edges)
        {
            VascularPort inlet = problem.Inlets[inIdx];
            float totalGroupFlow = 0f, meanOutR = 0f;
            foreach (int ok in assignedOutlets)
            {
                totalGroupFlow += MathF.Max(1e-4f, problem.Outlets[ok].FlowWeight);
                meanOutR += problem.Outlets[ok].RadiusMm;
            }
            meanOutR = assignedOutlets.Count > 0 ? meanOutR / assignedOutlets.Count : inlet.RadiusMm;
            float meanOutFlow = assignedOutlets.Count > 0 ? totalGroupFlow / assignedOutlets.Count : 1.0f;

            var inletNode = new MutableNode
            {
                Id = nodes.Count, Kind = VascularNodeKind.Inlet, Position = inlet.Position, AnchorPos = inletAnchor,
                Tangent = SafeNormalize(inlet.InwardTangent, Vector3.UnitX), PortIndex = inIdx,
                FlowWeight = totalGroupFlow, NominalRadiusMm = inlet.RadiusMm,
                RequiredClearanceMm = inlet.RadiusMm + problem.EvaluateWallThickness(inlet.RadiusMm)
            };
            nodes.Add(inletNode);
            if (assignedOutlets.Count == 0) return;

            var active = new List<ClusterItem>(assignedOutlets.Count);
            foreach (int ok in assignedOutlets)
            {
                VascularPort op = problem.Outlets[ok];
                float flow = MathF.Max(1e-4f, op.FlowWeight);
                float rNom = ComputeMurrayRadius(flow, meanOutFlow, meanOutR, inlet.RadiusMm, murrayExp, options.BaseChannelScale, limits.MinChannelRadiusMm);
                var outNode = new MutableNode
                {
                    Id = nodes.Count, Kind = VascularNodeKind.Outlet, Position = op.Position, AnchorPos = outletAnchors[ok],
                    Tangent = SafeNormalize(op.InwardTangent, Vector3.UnitZ), PortIndex = ok,
                    FlowWeight = flow, NominalRadiusMm = rNom, RequiredClearanceMm = rNom + problem.EvaluateWallThickness(rNom)
                };
                nodes.Add(outNode);
                float rootDist = rootField.SampleDistance(outNode.AnchorPos);
                if (!float.IsFinite(rootDist)) rootDist = Vector3.Distance(inletAnchor, outNode.AnchorPos);
                active.Add(new ClusterItem { NodeId = outNode.Id, AnchorPos = outNode.AnchorPos, FlowWeight = flow, RootGeoDist = MathF.Max(1.0f, rootDist), NominalRadiusMm = rNom });
            }

            var pairCache = new Dictionary<(int, int), PairEval>(active.Count * active.Count);
            var candidatePairs = new List<(int I, int J, float DistSq)>(64);
            while (active.Count > 1)
            {
                int bestI = 0, bestJ = 1;
                PairEval bestEval;

                if (active.Count == 2)
                {
                    // Last remaining pair: skip pair comparison and place initial root-split junction upstream toward inlet
                    ClusterItem c0 = active[0], c1 = active[1];
                    float qSum = c0.FlowWeight + c1.FlowWeight;
                    float rMerge = ComputeMurrayRadius(qSum, meanOutFlow, meanOutR, inlet.RadiusMm, murrayExp, options.BaseChannelScale, limits.MinChannelRadiusMm);
                    float mergeClr = rMerge + problem.EvaluateWallThickness(rMerge);
                    Vector3 rawSplit = Vector3.Lerp(inletNode.AnchorPos, 0.5f * (c0.AnchorPos + c1.AnchorPos), 0.35f);
                    Vector3 mergePos = geodesicField.ProjectToClearSpace(rawSplit, mergeClr);
                    float lRootM = rootField.SampleDistance(mergePos);
                    bestEval = new PairEval(0f, mergePos, float.IsFinite(lRootM) ? MathF.Max(1f, lRootM) : MathF.Max(1f, Vector3.Distance(inletNode.AnchorPos, mergePos)));
                }
                else
                {
                    bestEval = new(float.NegativeInfinity, 0.5f * (active[0].AnchorPos + active[1].AnchorPos), 1f);
                    CollectCandidatePairs(active, candidatePairs);

                    for (int pIdx = 0; pIdx < candidatePairs.Count; pIdx++)
                    {
                        var (i, j, _) = candidatePairs[pIdx];
                        ClusterItem ca = active[i], cb = active[j];
                        var key = ca.NodeId < cb.NodeId ? (ca.NodeId, cb.NodeId) : (cb.NodeId, ca.NodeId);
                        if (!pairCache.TryGetValue(key, out PairEval eval))
                        {
                            if (!geodesicField.HasClearLineOfSight(ca.AnchorPos, cb.AnchorPos, 0.0f))
                            {
                                if (bestEval.Savings > 0f) continue;
                                if (bestEval.Savings > float.NegativeInfinity)
                                {
                                    float qSum = ca.FlowWeight + cb.FlowWeight;
                                    float costSep = MathF.Pow(ca.FlowWeight, AlphaTopo) * ca.RootGeoDist + MathF.Pow(cb.FlowWeight, AlphaTopo) * cb.RootGeoDist;
                                    float upperBound = 0.25f * costSep - 0.75f * Vector3.Distance(ca.AnchorPos, cb.AnchorPos) * MathF.Pow(qSum, AlphaTopo);
                                    if (upperBound < bestEval.Savings - 1e-3f) continue;
                                }
                            }

                            eval = EvaluateClusterPair(inIdx, ca, cb, inletNode.AnchorPos, rootField, baseClearance,
                                meanOutFlow, meanOutR, inlet.RadiusMm, murrayExp, bias, problem, options, limits, geodesicField);
                            pairCache[key] = eval;
                        }

                        bool isBetter = eval.Savings > bestEval.Savings + 1e-4f
                            || (MathF.Abs(eval.Savings - bestEval.Savings) <= 1e-4f
                                && IsCanonicalPairSmaller(ca.NodeId, cb.NodeId, active[bestI].NodeId, active[bestJ].NodeId));
                        if (isBetter) { bestEval = eval; bestI = i; bestJ = j; }
                    }
                }

                ClusterItem a = active[bestI], b = active[bestJ];
                float mergedFlow = a.FlowWeight + b.FlowWeight;
                float mergedR = ComputeMurrayRadius(mergedFlow, meanOutFlow, meanOutR, inlet.RadiusMm, murrayExp, options.BaseChannelScale, limits.MinChannelRadiusMm);
                var jNode = new MutableNode
                {
                    Id = nodes.Count, Kind = VascularNodeKind.Junction, Position = bestEval.MergePos, AnchorPos = bestEval.MergePos,
                    Tangent = SafeNormalize(bestEval.MergePos - inletAnchor, Vector3.UnitX),
                    FlowWeight = mergedFlow, NominalRadiusMm = mergedR,
                    RequiredClearanceMm = mergedR + problem.EvaluateWallThickness(mergedR)
                };
                nodes.Add(jNode);
                AddDirectedEdge(edges, jNode, nodes[a.NodeId], problem, limits);
                AddDirectedEdge(edges, jNode, nodes[b.NodeId], problem, limits);

                active.RemoveAt(bestJ);
                active.RemoveAt(bestI);
                active.Add(new ClusterItem { NodeId = jNode.Id, AnchorPos = bestEval.MergePos, FlowWeight = mergedFlow, RootGeoDist = bestEval.MergeRootDist, NominalRadiusMm = mergedR });
            }

            AddDirectedEdge(edges, inletNode, nodes[active[0].NodeId], problem, limits);
        }

        private static void CollectCandidatePairs(List<ClusterItem> active, List<(int I, int J, float DistSq)> outPairs)
        {
            outPairs.Clear();
            int n = active.Count;
            if (n <= 6)
            {
                for (int i = 0; i < n; i++)
                    for (int j = i + 1; j < n; j++)
                        outPairs.Add((i, j, Vector3.DistanceSquared(active[i].AnchorPos, active[j].AnchorPos)));
            }
            else
            {
                const int K = 5;
                var added = new HashSet<int>(n * K);
                var neigh = new List<(int J, float DistSq)>(n);
                for (int i = 0; i < n; i++)
                {
                    neigh.Clear();
                    for (int j = 0; j < n; j++)
                        if (j != i) neigh.Add((j, Vector3.DistanceSquared(active[i].AnchorPos, active[j].AnchorPos)));
                    neigh.Sort((a, b) => a.DistSq.CompareTo(b.DistSq));
                    int take = Math.Min(K, neigh.Count);
                    for (int k = 0; k < take; k++)
                    {
                        int lo = Math.Min(i, neigh[k].J), hi = Math.Max(i, neigh[k].J);
                        if (added.Add(lo * n + hi))
                            outPairs.Add((lo, hi, neigh[k].DistSq));
                    }
                }
            }
            // Closest pairs first so high positive savings are established immediately before blocked pairs
            outPairs.Sort((a, b) => a.DistSq.CompareTo(b.DistSq));
        }

        private static PairEval EvaluateClusterPair(
            int inIdx, ClusterItem ca, ClusterItem cb, Vector3 inletAnchor, GeodesicDistanceField rootField, float baseClearance,
            float meanOutFlow, float meanOutR, float inletR, float murrayExp, float bias,
            VascularProblemSpec problem, VascularSynthesisOptions options, VascularHardLimits limits, IVascularGeodesicField geodesicField)
        {
            float qSum = ca.FlowWeight + cb.FlowWeight;
            float rMerge = ComputeMurrayRadius(qSum, meanOutFlow, meanOutR, inletR, murrayExp, options.BaseChannelScale, limits.MinChannelRadiusMm);
            float avgR = 0.5f * (ca.NominalRadiusMm + cb.NominalRadiusMm);
            float pairClr = MathF.Max(baseClearance, avgR + problem.EvaluateWallThickness(avgR));
            float mergeClr = rMerge + problem.EvaluateWallThickness(rMerge);

            float euclidAB = Vector3.Distance(ca.AnchorPos, cb.AnchorPos);
            bool hasLos = geodesicField.HasClearLineOfSight(ca.AnchorPos, cb.AnchorPos, 0.0f);
            float lenAB;
            Vector3 mid;
            if (hasLos)
            {
                lenAB = euclidAB;
                mid = 0.5f * (ca.AnchorPos + cb.AnchorPos);
            }
            else
            {
                IReadOnlyList<Vector3> pathAB = geodesicField.FindPath(ca.AnchorPos, cb.AnchorPos, pairClr, bias);
                lenAB = PolylineLength(pathAB);
                mid = SamplePolylineAtFraction(pathAB, 0.5f);
            }
            float detourRatio = lenAB / MathF.Max(1e-3f, euclidAB);
            IReadOnlyList<Vector3> rootToMid = rootField.NearestSourceIndex(mid) == inIdx
                ? rootField.ExtractPathTo(mid, pairClr)
                : geodesicField.FindPath(inletAnchor, mid, pairClr, bias);
            float rootToMidLen = PolylineLength(rootToMid);

            // Walk 25% upstream along the geodesic toward inlet, capped upstream of both children so near-root ports merge cleanly
            float minChildRoot = MathF.Min(ca.RootGeoDist, cb.RootGeoDist);
            float targetFrac = rootToMidLen > 1e-3f
                ? MathF.Min(0.75f, (0.85f * minChildRoot) / rootToMidLen)
                : 0.75f;
            Vector3 rawMerge = rootToMid.Count >= 2 ? SamplePolylineAtFraction(rootToMid, Math.Clamp(targetFrac, 0.05f, 0.75f)) : Vector3.Lerp(inletAnchor, mid, 0.75f);
            Vector3 mergePos = geodesicField.ProjectToClearSpace(rawMerge, mergeClr);

            float lRootM = rootField.SampleDistance(mergePos);
            if (!float.IsFinite(lRootM)) lRootM = MathF.Max(1.0f, targetFrac * rootToMidLen);

            float lMA = Vector3.Distance(mergePos, ca.AnchorPos);
            float lMB = Vector3.Distance(mergePos, cb.AnchorPos);
            float costSep = MathF.Pow(ca.FlowWeight, AlphaTopo) * ca.RootGeoDist + MathF.Pow(cb.FlowWeight, AlphaTopo) * cb.RootGeoDist;
            float costMrg = MathF.Pow(ca.FlowWeight, AlphaTopo) * lMA + MathF.Pow(cb.FlowWeight, AlphaTopo) * lMB + MathF.Pow(qSum, AlphaTopo) * lRootM;

            float antiBraidingPenalty = 0f;
            if (detourRatio > 1.30f || !hasLos)
            {
                float excess = MathF.Max(0f, detourRatio - 1.30f);
                antiBraidingPenalty = (0.75f + 1.5f * excess) * (costSep + lenAB * MathF.Pow(qSum, AlphaTopo));
            }
            return new PairEval(costSep - costMrg - antiBraidingPenalty, mergePos, MathF.Max(1.0f, lRootM));
        }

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
                        Vector3 nextPos = geodesicField.ProjectToClearSpace(v.AnchorPos + step, v.RequiredClearanceMm + 2.0f);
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

        private static void BuildFinalEdgesAndTargets(
            List<MutableNode> nodes, List<MutableEdge> edges, VascularSynthesisOptions options,
            IVascularGeodesicField geodesicField, EdgePathCache[] edgeCache, float bias)
        {
            var edgeLengths = new float[edges.Count];
            float reuseThreshSq = (1.5f * geodesicField.CellSizeMm) * (1.5f * geodesicField.CellSizeMm);

            for (int i = 0; i < edges.Count; i++)
            {
                MutableEdge e = edges[i];
                MutableNode u = nodes[e.StartNodeId], v = nodes[e.EndNodeId];

                IReadOnlyList<Vector3> corePath;
                if (geodesicField.HasClearLineOfSight(u.AnchorPos, v.AnchorPos, e.RequiredClearanceMm))
                {
                    corePath = new[] { u.AnchorPos, v.AnchorPos };
                }
                else if (edgeCache[i].Path is { Count: >= 2 } cached
                    && Vector3.DistanceSquared(u.AnchorPos, edgeCache[i].LastU) <= reuseThreshSq
                    && Vector3.DistanceSquared(v.AnchorPos, edgeCache[i].LastV) <= reuseThreshSq
                    && geodesicField.HasClearLineOfSight(u.AnchorPos, cached[1], e.RequiredClearanceMm)
                    && geodesicField.HasClearLineOfSight(cached[^2], v.AnchorPos, e.RequiredClearanceMm))
                {
                    var reused = new Vector3[cached.Count];
                    for (int k = 0; k < cached.Count; k++) reused[k] = cached[k];
                    reused[0] = u.AnchorPos;
                    reused[^1] = v.AnchorPos;
                    corePath = reused;
                }
                else
                {
                    // Fast 3-point clearance projection when straight chord is obstacle-free before full 3D A*
                    Vector3 m1 = geodesicField.ProjectToClearSpace(Vector3.Lerp(u.AnchorPos, v.AnchorPos, 0.33f), e.RequiredClearanceMm);
                    Vector3 m2 = geodesicField.ProjectToClearSpace(Vector3.Lerp(u.AnchorPos, v.AnchorPos, 0.67f), e.RequiredClearanceMm);
                    if (geodesicField.HasClearLineOfSight(u.AnchorPos, m1, e.RequiredClearanceMm)
                        && geodesicField.HasClearLineOfSight(m1, m2, e.RequiredClearanceMm)
                        && geodesicField.HasClearLineOfSight(m2, v.AnchorPos, e.RequiredClearanceMm))
                        corePath = new[] { u.AnchorPos, m1, m2, v.AnchorPos };
                    else
                        corePath = geodesicField.FindPath(u.AnchorPos, v.AnchorPos, e.RequiredClearanceMm, bias);
                }

                var raw = new List<Vector3>(corePath.Count + 2);
                if (u.Kind == VascularNodeKind.Inlet && Vector3.DistanceSquared(u.Position, u.AnchorPos) > 1e-4f) raw.Add(u.Position);
                for (int k = 0; k < corePath.Count; k++)
                    if (raw.Count == 0 || Vector3.DistanceSquared(raw[^1], corePath[k]) > 1e-6f) raw.Add(corePath[k]);
                if (v.Kind == VascularNodeKind.Outlet && Vector3.DistanceSquared(v.AnchorPos, v.Position) > 1e-4f) raw.Add(v.Position);
                if (raw.Count < 2) { raw.Clear(); raw.Add(u.Position); raw.Add(v.Position); }

                Vector3[] sampled = ResampleUniform(raw, 2.0f, 8, out float[] arcs, out float totalLen);
                edgeLengths[i] = totalLen;
                e.Points = sampled;
                e.TargetLengthMm = totalLen;

                int n = sampled.Length;
                var radii = new float[n];
                var fades = new float[n];
                float safeLen = MathF.Max(1e-3f, totalLen);
                float rStart = e.StartRadiusMm, rNom = e.NominalRadiusMm, rEnd = e.EndRadiusMm;
                float reqStart = MathF.Abs(rStart - rNom) > 1e-4f ? MathF.Max(1.8f * rNom, 4.5f * MathF.Abs(rStart - rNom)) : 0f;
                float reqEnd = MathF.Abs(rNom - rEnd) > 1e-4f ? MathF.Max(1.8f * rEnd, 4.5f * MathF.Abs(rNom - rEnd)) : 0f;
                float lStart = reqStart, lEnd = reqEnd;
                float maxTaperSpan = 0.95f * safeLen;
                if (lStart + lEnd > maxTaperSpan && lStart + lEnd > 1e-4f)
                {
                    float scale = maxTaperSpan / (lStart + lEnd);
                    lStart *= scale;
                    lEnd *= scale;
                }
                bool fadeStart = u.Kind == VascularNodeKind.Inlet, fadeEnd = v.Kind == VascularNodeKind.Outlet;

                for (int k = 0; k < n; k++)
                {
                    float s = arcs[k];
                    float r = rNom;
                    if (lStart > 1e-4f && s < lStart) r = rStart + (rNom - rStart) * CrossSectionSpec.SmoothStep(s / lStart);
                    else if (lEnd > 1e-4f && safeLen - s < lEnd) r = rNom + (rEnd - rNom) * CrossSectionSpec.SmoothStep((s - (safeLen - lEnd)) / lEnd);
                    radii[k] = r;

                    float uNorm = s / safeLen;
                    fades[k] = (fadeStart ? CrossSectionSpec.SmoothStep(uNorm / 0.12f) : 1.0f)
                             * (fadeEnd ? 1.0f - CrossSectionSpec.SmoothStep((uNorm - 0.82f) / 0.18f) : 1.0f);
                }
                e.RadiiMm = radii;
                e.EndCircularFades = fades;
            }

            for (int i = 0; i < nodes.Count; i++) if (nodes[i].Kind == VascularNodeKind.Junction && nodes[i].ParentEdgeId >= 0) { Vector3[] pts = edges[nodes[i].ParentEdgeId].Points; Vector3 tIn = pts.Length >= 2 ? SafeNormalize(pts[^1] - pts[^2], nodes[i].Tangent) : nodes[i].Tangent, wOut = Vector3.Zero; foreach (int ceId in nodes[i].ChildEdgeIds) wOut += edges[ceId].FlowWeight * SafeNormalize(nodes[edges[ceId].EndNodeId].AnchorPos - nodes[i].AnchorPos, tIn); nodes[i].Tangent = SafeNormalize(0.72f * tIn + 0.28f * SafeNormalize(wOut, tIn), tIn); }

            float balW = Math.Clamp(options.PathBalanceWeight, 0f, 1f);
            if (balW > 1e-4f)
            {
                var pathLenByOutlet = new Dictionary<int, float>();
                float maxPathLen = 0f;
                for (int i = 0; i < nodes.Count; i++)
                {
                    if (nodes[i].Kind != VascularNodeKind.Outlet) continue;
                    float len = 0f; int cur = i, guard = 0;
                    while (nodes[cur].ParentEdgeId >= 0 && guard++ < edges.Count) { int pe = nodes[cur].ParentEdgeId; len += edgeLengths[pe]; cur = edges[pe].StartNodeId; }
                    pathLenByOutlet[i] = len;
                    if (len > maxPathLen) maxPathLen = len;
                }
                for (int i = 0; i < edges.Count; i++)
                    if (pathLenByOutlet.TryGetValue(edges[i].EndNodeId, out float pLen))
                        edges[i].TargetLengthMm = MathF.Min(2.2f * edgeLengths[i], edgeLengths[i] + balW * MathF.Max(0f, maxPathLen - pLen));
            }
        }

        private static void AddDirectedEdge(
            List<MutableEdge> edges, MutableNode parent, MutableNode child, VascularProblemSpec problem, VascularHardLimits limits)
        {
            float rNom = MathF.Max(limits.MinChannelRadiusMm, child.NominalRadiusMm);
            var edge = new MutableEdge
            {
                Id = edges.Count, StartNodeId = parent.Id, EndNodeId = child.Id, FlowWeight = child.FlowWeight,
                NominalRadiusMm = rNom, StartRadiusMm = parent.NominalRadiusMm,
                EndRadiusMm = child.Kind == VascularNodeKind.Outlet ? problem.Outlets[child.PortIndex].RadiusMm : rNom,
                RequiredClearanceMm = rNom + problem.EvaluateWallThickness(rNom)
            };
            edges.Add(edge);
            parent.ChildEdgeIds.Add(edge.Id); parent.IncidentEdgeIds.Add(edge.Id);
            child.ParentEdgeId = edge.Id; child.IncidentEdgeIds.Add(edge.Id);
        }

        private static Vector3 ComputePortAnchor(VascularPort port, VascularProblemSpec problem, IVascularGeodesicField field)
        {
            float outerR = port.RadiusMm + problem.EvaluateWallThickness(port.RadiusMm);
            float lead = MathF.Max(port.StraightLeadInMm, MathF.Min(10.0f, outerR + 3.5f));
            return field.ProjectToClearSpace(port.Position + lead * SafeNormalize(port.InwardTangent, Vector3.UnitZ), outerR);
        }

        private static float ComputeMurrayRadius(float flow, float refFlow, float refR, float inletR, float exp, float scale, float minR) =>
            Math.Clamp(refR * MathF.Max(0.4f, scale) * MathF.Pow(MathF.Max(1e-4f, flow / MathF.Max(1e-4f, refFlow)), 1.0f / exp), minR, MathF.Max(inletR * 1.15f, refR * 4.0f));

        private static bool IsCanonicalPairSmaller(int a1, int b1, int a2, int b2) =>
            Math.Min(a1, b1) < Math.Min(a2, b2) || (Math.Min(a1, b1) == Math.Min(a2, b2) && Math.Max(a1, b1) < Math.Max(a2, b2));

        private static float PolylineLength(IReadOnlyList<Vector3> pts)
        {
            float sum = 0f; for (int i = 1; i < pts.Count; i++) sum += Vector3.Distance(pts[i - 1], pts[i]); return sum;
        }

        private static Vector3 SamplePolylineAtFraction(IReadOnlyList<Vector3> pts, float frac)
        {
            if (pts.Count == 0) return Vector3.Zero;
            if (pts.Count == 1) return pts[0];
            float total = PolylineLength(pts);
            if (total <= 1e-6f) return pts[0];
            float target = Math.Clamp(frac, 0f, 1f) * total, acc = 0f;
            for (int i = 1; i < pts.Count; i++)
            {
                float ds = Vector3.Distance(pts[i - 1], pts[i]);
                if (acc + ds >= target && ds > 1e-6f) return Vector3.Lerp(pts[i - 1], pts[i], (target - acc) / ds);
                acc += ds;
            }
            return pts[^1];
        }

        private static Vector3[] ResampleUniform(List<Vector3> raw, float maxStepMm, int minPoints, out float[] arcs, out float totalLen)
        {
            int m = raw.Count; var rawArcs = new float[m]; totalLen = 0f;
            for (int i = 1; i < m; i++) { totalLen += Vector3.Distance(raw[i - 1], raw[i]); rawArcs[i] = totalLen; }
            int count = Math.Max(minPoints, (int)MathF.Ceiling(totalLen / MathF.Max(0.25f, maxStepMm)) + 1);
            var pts = new Vector3[count]; arcs = new float[count];
            for (int k = 0, seg = 0; k < count; k++)
            {
                float s = totalLen * (k / (float)(count - 1)); arcs[k] = s;
                while (seg < m - 2 && rawArcs[seg + 1] < s) seg++;
                float span = rawArcs[seg + 1] - rawArcs[seg];
                pts[k] = Vector3.Lerp(raw[seg], raw[seg + 1], span > 1e-6f ? Math.Clamp((s - rawArcs[seg]) / span, 0f, 1f) : 0f);
            }
            pts[0] = raw[0]; pts[^1] = raw[^1]; return pts;
        }

        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback) => v.LengthSquared() > 1e-8f ? Vector3.Normalize(v) : fallback;
    }
}
