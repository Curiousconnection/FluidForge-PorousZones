using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Single Source of Truth for all 10 hard pre-CFD geometric gates and soft flow-quality diagnostics.
    /// </summary>
    public static class VascularQualityEvaluator
    {
        private const int ChunkSize = 12;
        private const float RadToDeg = 180.0f / MathF.PI;

        /// <summary>Exact list of the 9 hard pre-CFD gate names. Flow heuristics (incl. junction angles) are intentionally excluded.</summary>
        public static IReadOnlyList<string> HardGateNames { get; } = new[]
        {
            "KeepInClearance", "ObstacleClearance", "SelfIntersection", "UnintendedCrossOrMerge", "SliverGap",
            "MinBranchRadius", "MaxTaperSlope", "MinBendRadiusRatio", "FluidVolumeBounds"
        };

        /// <summary>
        /// Radius of the junction blend zone around a junction node. Every bifurcation has a crotch whose dividing wall
        /// grows from zero to the full gap; the zone reaches from the node out to where two diverging tubes of radii
        /// <paramref name="rMaxFluidMm"/> / <paramref name="rMinFluidMm"/> can first be <paramref name="minGapMm"/> apart
        /// (node blob + both tube radii + gap). Inside it the tubes are fused and the crotch is rounded by the voxel
        /// smooth blend (<c>VascularVoxelBuilder</c>); outside it every pair must satisfy the hard gap gates.
        /// Single source of truth for evaluator, spline optimizer and voxel builder.
        /// </summary>
        public static float JunctionBlendRadiusMm(float rMaxFluidMm, float rMinFluidMm, float minGapMm)
            => 2.0f * rMaxFluidMm + 2.0f * rMinFluidMm + minGapMm;

        /// <summary>Evaluates all hard gates and soft diagnostics on <paramref name="graph"/> against <paramref name="problem"/>.</summary>
        public static VascularQualityReport Evaluate(VascularTopologyGraph graph, VascularProblemSpec problem)
        {
            ArgumentNullException.ThrowIfNull(graph);
            ArgumentNullException.ThrowIfNull(problem);

            VascularHardLimits limits = problem.Limits ?? VascularHardLimits.Default;
            SectionFactorTable factorTable = problem.CrossSection.BuildFactorTable();
            int edgeCount = graph.Edges.Count;
            var edgeArcs = new float[edgeCount][];
            var edgeLengths = new float[edgeCount];
            var edgeMins = new Vector3[edgeCount];
            var edgeMaxs = new Vector3[edgeCount];
            var chunkMins = new Vector3[edgeCount][];
            var chunkMaxs = new Vector3[edgeCount][];
            var edgeMidpoints = new Vector3[edgeCount];
            var edgeNominalRadii = new float[edgeCount];

            float minKeepInClearance = float.MaxValue, minObstacleClearance = float.MaxValue;
            float minBranchRadius = float.MaxValue, maxTaperSlope = 0f, minBendRadiusRatio = float.MaxValue;
            float totalLengthMm = 0f, estimatedFluidVolumeMm3 = 0f, maxNormalizedTortuosity = 0f, maxExcessTurnAngleDeg = 0f;
            var loc = new GateLocations();

            for (int eIdx = 0; eIdx < edgeCount; eIdx++)
            {
                VascularGraphEdge edge = graph.Edges[eIdx];
                IReadOnlyList<Vector3> pts = edge.Points;
                IReadOnlyList<float> radii = edge.RadiiMm;
                IReadOnlyList<float> fades = edge.EndCircularFades;
                int n = pts.Count;
                float nominalR = MathF.Max(0.5f, 0.5f * (edge.StartRadiusMm + edge.EndRadiusMm));
                edgeNominalRadii[eIdx] = nominalR;

                if (n == 0)
                {
                    edgeArcs[eIdx] = Array.Empty<float>();
                    chunkMins[eIdx] = Array.Empty<Vector3>();
                    chunkMaxs[eIdx] = Array.Empty<Vector3>();
                    continue;
                }

                var arcs = new float[n];
                float total = 0f;
                Vector3 eMin = pts[0], eMax = pts[0];
                int numChunks = (Math.Max(0, n - 1) + ChunkSize - 1) / ChunkSize;
                var cMins = new Vector3[numChunks];
                var cMaxs = new Vector3[numChunks];
                for (int c = 0; c < numChunks; c++) { cMins[c] = new Vector3(float.MaxValue); cMaxs[c] = new Vector3(float.MinValue); }

                for (int k = 1; k < n; k++)
                {
                    Vector3 prev = pts[k - 1], cur = pts[k], seg = cur - prev;
                    float ds = seg.Length();
                    total += ds;
                    arcs[k] = total;
                    eMin = Vector3.Min(eMin, cur);
                    eMax = Vector3.Max(eMax, cur);
                    int cIdx = (k - 1) / ChunkSize;
                    cMins[cIdx] = Vector3.Min(cMins[cIdx], Vector3.Min(prev, cur));
                    cMaxs[cIdx] = Vector3.Max(cMaxs[cIdx], Vector3.Max(prev, cur));

                    float r0 = GetRadius(radii, k - 1, nominalR), r1 = GetRadius(radii, k, nominalR);
                    if (ds > 1e-4f)
                    {
                        float slope = MathF.Abs(r1 - r0) / ds;
                        if (slope > maxTaperSlope) { maxTaperSlope = slope; loc.Taper = cur; }
                        (float areaFactor, _) = factorTable.Sample(seg / ds);
                        float rMid = 0.5f * (r0 + r1);
                        estimatedFluidVolumeMm3 += MathF.PI * rMid * rMid * areaFactor * ds;
                    }
                }

                edgeArcs[eIdx] = arcs;
                edgeLengths[eIdx] = total;
                edgeMins[eIdx] = eMin;
                edgeMaxs[eIdx] = eMax;
                chunkMins[eIdx] = cMins;
                chunkMaxs[eIdx] = cMaxs;
                edgeMidpoints[eIdx] = SamplePointAtArcLength(pts, arcs, 0.5f * total);
                totalLengthMm += total;

                if (n >= 2)
                {
                    float chord = Vector3.Distance(pts[0], pts[n - 1]);
                    if (chord > 1e-3f) maxNormalizedTortuosity = MathF.Max(maxNormalizedTortuosity, total / chord);
                }
                if (n >= 4)
                {
                    float totalTurnDeg = ComputeTotalTurningAngleDeg(pts);
                    float endTurnDeg = MathF.Acos(Math.Clamp(Vector3.Dot(EstimateTangent(pts, 0), EstimateTangent(pts, n - 1)), -1f, 1f)) * RadToDeg;
                    maxExcessTurnAngleDeg = MathF.Max(maxExcessTurnAngleDeg, MathF.Max(0f, totalTurnDeg - endTurnDeg));
                }

                VascularGraphNode startNode = graph.Nodes[edge.StartNodeId], endNode = graph.Nodes[edge.EndNodeId];
                bool hasInletPort = startNode.Kind == VascularNodeKind.Inlet && startNode.PortIndex >= 0 && startNode.PortIndex < problem.Inlets.Count;
                bool hasOutletPort = endNode.Kind == VascularNodeKind.Outlet && endNode.PortIndex >= 0 && endNode.PortIndex < problem.Outlets.Count;
                VascularPort inletPort = hasInletPort ? problem.Inlets[startNode.PortIndex] : default;
                VascularPort outletPort = hasOutletPort ? problem.Outlets[endNode.PortIndex] : default;
                Vector3 inletTan = hasInletPort && inletPort.InwardTangent.LengthSquared() > 1e-8f ? Vector3.Normalize(inletPort.InwardTangent) : Vector3.UnitX;
                Vector3 outletTan = hasOutletPort && outletPort.InwardTangent.LengthSquared() > 1e-8f ? Vector3.Normalize(outletPort.InwardTangent) : Vector3.UnitZ;
                VascularPortOpening inOpen = hasInletPort ? VascularPortOpening.Create(inletPort, problem.KeepIn) : default;
                VascularPortOpening outOpen = hasOutletPort ? VascularPortOpening.Create(outletPort, problem.KeepIn) : default;

                for (int k = 0; k < n; k++)
                {
                    Vector3 pos = pts[k], tangent = EstimateTangent(pts, k);
                    float rFluid = GetRadius(radii, k, nominalR), endFade = GetFade(fades, k);
                    if (rFluid < minBranchRadius) { minBranchRadius = rFluid; loc.Radius = pos; }

                    if (problem.KeepIn != null)
                    {
                        float dKeepIn = problem.KeepIn.EvaluateDistanceAndGradient(pos, out Vector3 inwardGrad);
                        float outerR = problem.EvaluateOuterRadius(rFluid, -inwardGrad, tangent, endFade);
                        bool inInletEntry = hasInletPort && arcs[k] <= inOpen.EntryLength(inletPort.StraightLeadInMm, outerR) + 1.0f && Vector3.Dot(inwardGrad, inletTan) > 0.5f;
                        bool inOutletEntry = hasOutletPort && (total - arcs[k]) <= outOpen.EntryLength(outletPort.StraightLeadInMm, outerR) + 1.0f && Vector3.Dot(inwardGrad, outletTan) > 0.5f;
                        float allowance = 0f;
                        if (inInletEntry || inOutletEntry)
                        {
                            Vector3 effTan = (k == 0 && hasInletPort) ? inletTan : (k == n - 1 && hasOutletPort) ? -outletTan : tangent;
                            float dotNT = Math.Clamp(Vector3.Dot(inwardGrad, effTan), -1f, 1f);
                            float fullR = outerR;
                            outerR *= MathF.Sqrt(MathF.Max(0f, 1f - dotNT * dotNT));
                            if (inInletEntry) allowance = inOpen.Allowance(fullR, inOpen.Depth(pos));
                            if (inOutletEntry) allowance = MathF.Max(allowance, outOpen.Allowance(fullR, outOpen.Depth(pos)));
                        }
                        float keepClr = (dKeepIn - outerR) + allowance;
                        if (keepClr < minKeepInClearance) { minKeepInClearance = keepClr; loc.KeepIn = pos; }
                    }
                    if (problem.Obstacles != null)
                    {
                        for (int o = 0; o < problem.Obstacles.Count; o++)
                        {
                            VascularObstacleSpec obs = problem.Obstacles[o];
                            float dObs = obs.Sdf.EvaluateDistanceAndGradient(pos, out Vector3 outwardGrad);
                            float margin = (dObs - problem.EvaluateOuterRadius(rFluid, -outwardGrad, tangent, endFade)) - obs.RequiredClearanceMm;
                            if (margin < minObstacleClearance) { minObstacleClearance = margin; loc.Obstacle = pos; }
                        }
                    }
                }

                float refDiameter = 2.0f * nominalR;
                if (total > 2.0f && n >= 3)
                {
                    float wArc = MathF.Min(0.40f * total, Math.Clamp(0.40f * refDiameter, 1.5f, 3.0f));
                    for (int k = 1; k < n - 1; k++)
                    {
                        float sCur = arcs[k];
                        if (sCur < wArc || total - sCur < wArc) continue;
                        float rc = ComputeDiscreteCircumradius(
                            SamplePointAtArcLength(pts, arcs, sCur - wArc), pts[k],
                            SamplePointAtArcLength(pts, arcs, sCur + wArc));
                        if (float.IsFinite(rc) && rc < 1e4f && rc / refDiameter < minBendRadiusRatio) { minBendRadiusRatio = rc / refDiameter; loc.Bend = pts[k]; }
                    }
                }
            }

            EvaluateJunctions(graph, edgeArcs, edgeLengths, edgeNominalRadii, ref loc,
                out float maxJunctionTurnAngleDeg, out float minBifurcationAngleDeg, out float maxBifurcationAngleDeg, out int bifCount);
            EvaluatePairwiseClearances(graph, problem, limits, edgeArcs, edgeLengths, edgeMins, edgeMaxs, chunkMins, chunkMaxs, edgeNominalRadii, NodeRadii(graph), ref loc,
                out int selfIntersectionCount, out int unintendedCrossOrMergeCount, out int sliverGapCount, out float minUnbundledGapMm);

            if (minKeepInClearance > 1e5f) minKeepInClearance = 100.0f;
            if (minObstacleClearance > 1e5f) minObstacleClearance = 100.0f;
            if (minBranchRadius > 1e5f) minBranchRadius = 0.0f;
            if (minBendRadiusRatio > 1e5f) minBendRadiusRatio = 10.0f;

            var gates = BuildHardGates(limits, minKeepInClearance, minObstacleClearance, selfIntersectionCount,
                unintendedCrossOrMergeCount, sliverGapCount, minUnbundledGapMm, minBranchRadius, maxTaperSlope,
                minBendRadiusRatio, estimatedFluidVolumeMm3, loc);

            bool isFeasible = true;
            float minHardMargin = float.PositiveInfinity;
            for (int i = 0; i < gates.Count; i++)
            {
                if (!gates[i].Passed) isFeasible = false;
                if (gates[i].NormalizedMargin < minHardMargin) minHardMargin = gates[i].NormalizedMargin;
            }
            if (!float.IsFinite(minHardMargin)) minHardMargin = 0f;

            return new VascularQualityReport(
                minKeepInClearance, minObstacleClearance, selfIntersectionCount, unintendedCrossOrMergeCount,
                sliverGapCount, minUnbundledGapMm, minBranchRadius, maxTaperSlope, minBendRadiusRatio,
                maxJunctionTurnAngleDeg, minBifurcationAngleDeg, maxBifurcationAngleDeg, maxNormalizedTortuosity,
                maxExcessTurnAngleDeg, totalLengthMm, estimatedFluidVolumeMm3,
                ComputeMeanJunctionDistanceToInlets(graph), ComputeMeanPairwiseSpread(edgeMidpoints),
                gates, isFeasible, minHardMargin);
        }

        private static IReadOnlyList<VascularGateResult> BuildHardGates(
            VascularHardLimits limits, float minKeepInClearance, float minObstacleClearance,
            int selfIntersectionCount, int unintendedCrossOrMergeCount, int sliverGapCount,
            float minUnbundledGapMm, float minBranchRadius, float maxTaperSlope,
            float minBendRadiusRatio, float estimatedFluidVolumeMm3, GateLocations loc)
        {
            float sliverMargin = (minUnbundledGapMm - limits.MinUnbundledGapMm) / MathF.Max(0.5f, limits.MinUnbundledGapMm);
            bool sliverPassed = sliverGapCount == 0 && minUnbundledGapMm >= limits.MinUnbundledGapMm;
            bool volMinOk = estimatedFluidVolumeMm3 >= limits.MinFluidVolumeMm3;
            bool volMaxOk = float.IsPositiveInfinity(limits.MaxFluidVolumeMm3) || estimatedFluidVolumeMm3 <= limits.MaxFluidVolumeMm3;
            float volMinMargin = limits.MinFluidVolumeMm3 > 1e-3f ? (estimatedFluidVolumeMm3 - limits.MinFluidVolumeMm3) / limits.MinFluidVolumeMm3 : 1.0f;
            float volMaxMargin = float.IsFinite(limits.MaxFluidVolumeMm3) && limits.MaxFluidVolumeMm3 > 1e-3f
                ? (limits.MaxFluidVolumeMm3 - estimatedFluidVolumeMm3) / limits.MaxFluidVolumeMm3 : 1.0f;

            return new[]
            {
                new VascularGateResult(HardGateNames[0], minKeepInClearance, limits.MinKeepInClearanceMm, minKeepInClearance >= limits.MinKeepInClearanceMm, (minKeepInClearance - limits.MinKeepInClearanceMm) / 2.0f, loc.KeepIn),
                new VascularGateResult(HardGateNames[1], minObstacleClearance, 0.0f, minObstacleClearance >= 0.0f, minObstacleClearance / 2.0f, loc.Obstacle),
                new VascularGateResult(HardGateNames[2], selfIntersectionCount, 0.0f, selfIntersectionCount == 0, selfIntersectionCount == 0 ? 1.0f : -selfIntersectionCount, loc.Self),
                new VascularGateResult(HardGateNames[3], unintendedCrossOrMergeCount, 0.0f, unintendedCrossOrMergeCount == 0, unintendedCrossOrMergeCount == 0 ? 1.0f : -unintendedCrossOrMergeCount, loc.Cross),
                new VascularGateResult(HardGateNames[4], minUnbundledGapMm, limits.MinUnbundledGapMm, sliverPassed, sliverPassed ? MathF.Max(0f, sliverMargin) : MathF.Min(-1e-3f, sliverMargin), loc.Gap),
                new VascularGateResult(HardGateNames[5], minBranchRadius, limits.MinChannelRadiusMm, minBranchRadius >= limits.MinChannelRadiusMm, (minBranchRadius - limits.MinChannelRadiusMm) / MathF.Max(0.5f, limits.MinChannelRadiusMm), loc.Radius),
                new VascularGateResult(HardGateNames[6], maxTaperSlope, limits.MaxTaperSlope, maxTaperSlope <= limits.MaxTaperSlope, (limits.MaxTaperSlope - maxTaperSlope) / MathF.Max(0.1f, limits.MaxTaperSlope), loc.Taper),
                new VascularGateResult(HardGateNames[7], minBendRadiusRatio, limits.MinBendRadiusRatio, minBendRadiusRatio >= limits.MinBendRadiusRatio, (minBendRadiusRatio - limits.MinBendRadiusRatio) / MathF.Max(0.25f, limits.MinBendRadiusRatio), loc.Bend),
                new VascularGateResult(HardGateNames[8], estimatedFluidVolumeMm3, limits.MaxFluidVolumeMm3, volMinOk && volMaxOk, MathF.Min(volMinMargin, volMaxMargin))
            };
        }

        private static void EvaluateJunctions(
            VascularTopologyGraph graph, float[][] edgeArcs, float[] edgeLengths, float[] edgeNominalRadii,
            ref GateLocations loc, out float maxJunctionTurnAngleDeg,
            out float minBifurcationAngleDeg, out float maxBifurcationAngleDeg, out int bifCount)
        {
            maxJunctionTurnAngleDeg = 0f;
            minBifurcationAngleDeg = float.MaxValue;
            maxBifurcationAngleDeg = 0f;
            bifCount = 0;

            var incoming = new List<int>(4);
            var outgoing = new List<int>(4);
            var exitTangents = new List<Vector3>(4);

            for (int nIdx = 0; nIdx < graph.Nodes.Count; nIdx++)
            {
                VascularGraphNode node = graph.Nodes[nIdx];
                if (node.Kind != VascularNodeKind.Junction || node.IncidentEdgeIds.Count < 2) continue;

                incoming.Clear();
                outgoing.Clear();
                exitTangents.Clear();
                for (int i = 0; i < node.IncidentEdgeIds.Count; i++)
                {
                    int eId = node.IncidentEdgeIds[i];
                    if (eId < 0 || eId >= graph.Edges.Count) continue;
                    VascularGraphEdge e = graph.Edges[eId];
                    if (e.EndNodeId == node.Id) incoming.Add(eId);
                    else if (e.StartNodeId == node.Id) outgoing.Add(eId);
                }

                float refParentR = incoming.Count > 0 ? edgeNominalRadii[incoming[0]] : 3.0f;
                for (int i = 0; i < outgoing.Count; i++)
                {
                    int eId = outgoing[i];
                    float deltaS = MathF.Min(0.45f * edgeLengths[eId], MathF.Max(2.0f * refParentR, 6.0f));
                    exitTangents.Add(EstimateDirectionAtArcLength(graph.Edges[eId].Points, edgeArcs[eId], deltaS));
                }

                if (outgoing.Count >= 2)
                {
                    bifCount++;
                    for (int a = 0; a < exitTangents.Count; a++)
                        for (int b = a + 1; b < exitTangents.Count; b++)
                        {
                            float ang = MathF.Acos(Math.Clamp(Vector3.Dot(exitTangents[a], exitTangents[b]), -1f, 1f)) * RadToDeg;
                            if (ang < minBifurcationAngleDeg) { minBifurcationAngleDeg = ang; loc.Junction = node.Position; }
                            if (ang > maxBifurcationAngleDeg) maxBifurcationAngleDeg = ang;
                        }
                }

                for (int ii = 0; ii < incoming.Count; ii++)
                {
                    int peId = incoming[ii];
                    VascularGraphEdge pe = graph.Edges[peId];
                    Vector3 tIn = EstimateTangent(pe.Points, pe.Points.Count - 1);
                    for (int oi = 0; oi < outgoing.Count; oi++)
                    {
                        // Diagnostic only: a junction is a fused blend, not a bend; its validity is checked geometrically
                        // by the pairwise gap gates outside JunctionBlendRadiusMm.
                        float turnDeg = MathF.Acos(Math.Clamp(Vector3.Dot(tIn, exitTangents[oi]), -1f, 1f)) * RadToDeg;
                        if (turnDeg > maxJunctionTurnAngleDeg) { maxJunctionTurnAngleDeg = turnDeg; loc.Junction = node.Position; }
                    }
                }
            }

            if (bifCount == 0) { minBifurcationAngleDeg = 0f; maxBifurcationAngleDeg = 0f; }
        }

        private static void EvaluatePairwiseClearances(
            VascularTopologyGraph graph, VascularProblemSpec problem, VascularHardLimits limits,
            float[][] edgeArcs, float[] edgeLengths, Vector3[] edgeMins, Vector3[] edgeMaxs,
            Vector3[][] chunkMins, Vector3[][] chunkMaxs, float[] edgeNominalRadii, float[] nodeRadii, ref GateLocations loc,
            out int selfIntersectionCount, out int unintendedCrossOrMergeCount,
            out int sliverGapCount, out float minUnbundledGapMm)
        {
            selfIntersectionCount = 0;
            unintendedCrossOrMergeCount = 0;
            sliverGapCount = 0;
            minUnbundledGapMm = 99.0f;
            int edgeCount = graph.Edges.Count;
            float maxRadFactor = problem.CrossSection.MaxRadiusFactor;

            for (int i = 0; i < edgeCount; i++)
            {
                VascularGraphEdge ea = graph.Edges[i];
                int na = ea.Points.Count;
                if (na < 2) continue;

                float rNomA = edgeNominalRadii[i], wallA = problem.EvaluateWallThickness(rNomA);
                float minBendArcThresh = MathF.PI * MathF.Max(limits.MinBendRadiusRatio * 2.0f * rNomA, rNomA + wallA) + 2.0f;
                float selfPad = 2.0f * rNomA * maxRadFactor + limits.MinUnbundledGapMm + 1.0f;
                int chunksA = chunkMins[i].Length;

                for (int ca = 0; ca < chunksA; ca++)
                {
                    int saStart = ca * ChunkSize, saEnd = Math.Min(na - 1, saStart + ChunkSize);
                    for (int cb = ca; cb < chunksA; cb++)
                    {
                        if (cb > ca && !AabbOverlaps(chunkMins[i][ca], chunkMaxs[i][ca], chunkMins[i][cb], chunkMaxs[i][cb], selfPad)) continue;
                        int sbStart = cb * ChunkSize, sbEnd = Math.Min(na - 1, sbStart + ChunkSize);
                        for (int sa = saStart; sa < saEnd; sa++)
                        {
                            float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                            Vector3 midA = 0.5f * (ea.Points[sa] + ea.Points[sa + 1]);
                            float halfLenA = 0.5f * Vector3.Distance(ea.Points[sa], ea.Points[sa + 1]);
                            for (int sb = Math.Max(sbStart, sa + 2); sb < sbEnd; sb++)
                            {
                                if (0.5f * (edgeArcs[i][sb] + edgeArcs[i][sb + 1]) - arcA <= minBendArcThresh) continue;
                                float halfSum = halfLenA + 0.5f * Vector3.Distance(ea.Points[sb], ea.Points[sb + 1]) + selfPad;
                                if (Vector3.DistanceSquared(midA, 0.5f * (ea.Points[sb] + ea.Points[sb + 1])) > halfSum * halfSum) continue;
                                float gap = EvaluateSegmentFluidGap(ea, sa, rNomA, ea, sb, rNomA, problem.CrossSection);
                                if (gap < minUnbundledGapMm) { minUnbundledGapMm = gap; loc.Gap = midA; }
                                if (gap < 0.0f) { selfIntersectionCount++; loc.Self = midA; }
                                else if (gap < limits.MinUnbundledGapMm) sliverGapCount++;
                            }
                        }
                    }
                }

                for (int j = i + 1; j < edgeCount; j++)
                {
                    VascularGraphEdge eb = graph.Edges[j];
                    int nb = eb.Points.Count;
                    if (nb < 2) continue;

                    float rNomB = edgeNominalRadii[j], wallB = problem.EvaluateWallThickness(rNomB);
                    float pairPad = (rNomA + rNomB) * maxRadFactor + limits.MinUnbundledGapMm + 1.0f;
                    if (!AabbOverlaps(edgeMins[i], edgeMaxs[i], edgeMins[j], edgeMaxs[j], pairPad)) continue;

                    bool shareStart = ea.StartNodeId == eb.StartNodeId, shareEnd = ea.EndNodeId == eb.EndNodeId;
                    bool endToStart = ea.EndNodeId == eb.StartNodeId, startToEnd = eb.EndNodeId == ea.StartNodeId;
                    float rSum = rNomA + rNomB, rtSum = rSum + wallA + wallB;
                    float siblingCrotch = JunctionBlendRadiusMm(nodeRadii[ea.StartNodeId], MathF.Min(rNomA, rNomB), limits.MinUnbundledGapMm);
                    float chainCrotch = 1.5f * rtSum;
                    int chunksB = chunkMins[j].Length;

                    for (int ca = 0; ca < chunksA; ca++)
                    {
                        int saStart = ca * ChunkSize, saEnd = Math.Min(na - 1, saStart + ChunkSize);
                        for (int cb = 0; cb < chunksB; cb++)
                        {
                            if (!AabbOverlaps(chunkMins[i][ca], chunkMaxs[i][ca], chunkMins[j][cb], chunkMaxs[j][cb], pairPad)) continue;
                            int sbStart = cb * ChunkSize, sbEnd = Math.Min(nb - 1, sbStart + ChunkSize);
                            for (int sa = saStart; sa < saEnd; sa++)
                            {
                                float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]), arcAFromEnd = edgeLengths[i] - arcA;
                                Vector3 midA = 0.5f * (ea.Points[sa] + ea.Points[sa + 1]);
                                float halfLenA = 0.5f * Vector3.Distance(ea.Points[sa], ea.Points[sa + 1]);
                                for (int sb = sbStart; sb < sbEnd; sb++)
                                {
                                    float arcB = 0.5f * (edgeArcs[j][sb] + edgeArcs[j][sb + 1]), arcBFromEnd = edgeLengths[j] - arcB;
                                    if (shareStart && arcA <= siblingCrotch && arcB <= siblingCrotch) continue;
                                    if (shareEnd && arcAFromEnd <= siblingCrotch && arcBFromEnd <= siblingCrotch) continue;
                                    if (endToStart && arcAFromEnd <= chainCrotch && arcB <= chainCrotch) continue;
                                    if (startToEnd && arcA <= chainCrotch && arcBFromEnd <= chainCrotch) continue;

                                    float halfSum = halfLenA + 0.5f * Vector3.Distance(eb.Points[sb], eb.Points[sb + 1]) + pairPad;
                                    if (Vector3.DistanceSquared(midA, 0.5f * (eb.Points[sb] + eb.Points[sb + 1])) > halfSum * halfSum) continue;
                                    float gap = EvaluateSegmentFluidGap(ea, sa, rNomA, eb, sb, rNomB, problem.CrossSection);
                                    if (gap < minUnbundledGapMm) { minUnbundledGapMm = gap; loc.Gap = midA; }
                                    if (gap < 0.0f) { unintendedCrossOrMergeCount++; loc.Cross = midA; }
                                    else if (gap < limits.MinUnbundledGapMm) sliverGapCount++;
                                }
                            }
                        }
                    }
                }
            }
        }

        private static float EvaluateSegmentFluidGap(
            VascularGraphEdge ea, int sa, float rNomA, VascularGraphEdge eb, int sb, float rNomB, CrossSectionSpec section)
        {
            Vector3 a0 = ea.Points[sa], a1 = ea.Points[sa + 1], b0 = eb.Points[sb], b1 = eb.Points[sb + 1];
            float d = SegmentToSegmentDistance(a0, a1, b0, b1, out Vector3 ca, out Vector3 cb);
            float ra = 0.5f * (GetRadius(ea.RadiiMm, sa, rNomA) + GetRadius(ea.RadiiMm, sa + 1, rNomA));
            float rb = 0.5f * (GetRadius(eb.RadiiMm, sb, rNomB) + GetRadius(eb.RadiiMm, sb + 1, rNomB));
            if (section.Profile == CrossSectionProfile.Circular) return d - ra - rb;

            Vector3 diff = cb - ca;
            Vector3 dirAB = diff.LengthSquared() > 1e-8f ? Vector3.Normalize(diff) : Vector3.UnitZ;
            Vector3 tanA = (a1 - a0).LengthSquared() > 1e-8f ? Vector3.Normalize(a1 - a0) : Vector3.UnitZ;
            Vector3 tanB = (b1 - b0).LengthSquared() > 1e-8f ? Vector3.Normalize(b1 - b0) : Vector3.UnitZ;
            float fadeA = 0.5f * (GetFade(ea.EndCircularFades, sa) + GetFade(ea.EndCircularFades, sa + 1));
            float fadeB = 0.5f * (GetFade(eb.EndCircularFades, sb) + GetFade(eb.EndCircularFades, sb + 1));
            return d - section.Radius(ra, dirAB, tanA, fadeA) - section.Radius(rb, -dirAB, tanB, fadeB);
        }

        private static float ComputeMeanJunctionDistanceToInlets(VascularTopologyGraph graph)
        {
            var inlets = new List<Vector3>(4);
            for (int i = 0; i < graph.Nodes.Count; i++)
                if (graph.Nodes[i].Kind == VascularNodeKind.Inlet) inlets.Add(graph.Nodes[i].Position);
            if (inlets.Count == 0) return 0f;
            float sum = 0f; int count = 0;
            for (int i = 0; i < graph.Nodes.Count; i++)
            {
                if (graph.Nodes[i].Kind != VascularNodeKind.Junction) continue;
                float best = float.MaxValue;
                for (int k = 0; k < inlets.Count; k++) best = MathF.Min(best, Vector3.Distance(graph.Nodes[i].Position, inlets[k]));
                sum += best; count++;
            }
            return count > 0 ? sum / count : 0f;
        }

        private static float ComputeMeanPairwiseSpread(Vector3[] midpoints)
        {
            int n = midpoints.Length;
            if (n < 2) return 0f;
            float sum = 0f; int pairs = 0;
            for (int i = 0; i < n; i++)
                for (int j = i + 1; j < n; j++) { sum += Vector3.Distance(midpoints[i], midpoints[j]); pairs++; }
            return pairs > 0 ? sum / pairs : 0f;
        }

        /// <summary>Largest fluid radius of any tube end meeting at each node (the junction blob radius).</summary>
        public static float[] NodeRadii(VascularTopologyGraph graph)
        {
            var r = new float[graph.Nodes.Count];
            foreach (VascularGraphEdge e in graph.Edges)
            {
                r[e.StartNodeId] = MathF.Max(r[e.StartNodeId], e.StartRadiusMm);
                r[e.EndNodeId] = MathF.Max(r[e.EndNodeId], e.EndRadiusMm);
            }
            return r;
        }

        /// <summary>World positions of the worst measured value per hard gate (failure localisation).</summary>
        private struct GateLocations { public Vector3 KeepIn, Obstacle, Self, Cross, Gap, Radius, Taper, Bend, Junction; }

        private static float GetRadius(IReadOnlyList<float> radii, int idx, float fallback) => idx >= 0 && idx < radii.Count ? radii[idx] : fallback;
        private static float GetFade(IReadOnlyList<float> fades, int idx) => idx >= 0 && idx < fades.Count ? fades[idx] : 1.0f;
        private static bool AabbOverlaps(Vector3 minA, Vector3 maxA, Vector3 minB, Vector3 maxB, float pad)
            => minA.X - pad <= maxB.X && maxA.X + pad >= minB.X && minA.Y - pad <= maxB.Y && maxA.Y + pad >= minB.Y && minA.Z - pad <= maxB.Z && maxA.Z + pad >= minB.Z;

        private static Vector3 EstimateTangent(IReadOnlyList<Vector3> pts, int idx)
        {
            int n = pts.Count;
            if (n < 2) return Vector3.UnitZ;
            Vector3 d = idx == 0 ? pts[1] - pts[0] : idx == n - 1 ? pts[n - 1] - pts[n - 2] : pts[idx + 1] - pts[idx - 1];
            return d.LengthSquared() > 1e-8f ? Vector3.Normalize(d) : Vector3.UnitZ;
        }

        private static Vector3 SamplePointAtArcLength(IReadOnlyList<Vector3> pts, float[] arcs, float s)
        {
            int n = pts.Count;
            if (n == 0) return Vector3.Zero;
            if (n == 1 || s <= 0f) return pts[0];
            if (s >= arcs[n - 1]) return pts[n - 1];
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int mid = (lo + hi) >> 1; if (arcs[mid] <= s) lo = mid; else hi = mid; }
            return Vector3.Lerp(pts[lo], pts[hi], Math.Clamp((s - arcs[lo]) / MathF.Max(1e-6f, arcs[hi] - arcs[lo]), 0f, 1f));
        }

        private static Vector3 EstimateDirectionAtArcLength(IReadOnlyList<Vector3> pts, float[] arcs, float s)
        {
            if (pts.Count < 2) return Vector3.UnitZ;
            float total = arcs[arcs.Length - 1], s0 = Math.Clamp(s - 0.5f, 0f, total), s1 = Math.Clamp(s + 0.5f, 0f, total);
            if (s1 - s0 < 1e-3f) { s0 = 0f; s1 = total; }
            Vector3 d = SamplePointAtArcLength(pts, arcs, s1) - SamplePointAtArcLength(pts, arcs, s0);
            return d.LengthSquared() > 1e-8f ? Vector3.Normalize(d) : EstimateTangent(pts, 0);
        }

        private static float ComputeTotalTurningAngleDeg(IReadOnlyList<Vector3> pts)
        {
            float sum = 0f; Vector3 prevDir = Vector3.Zero; bool hasPrev = false;
            for (int i = 1; i < pts.Count; i++)
            {
                Vector3 d = pts[i] - pts[i - 1]; float len = d.Length();
                if (len < 1e-4f) continue;
                Vector3 dir = d / len;
                if (hasPrev) sum += MathF.Acos(Math.Clamp(Vector3.Dot(prevDir, dir), -1f, 1f)) * RadToDeg;
                prevDir = dir; hasPrev = true;
            }
            return sum;
        }

        private static float ComputeDiscreteCircumradius(Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 ab = b - a, bc = c - b, ca = a - c;
            float twiceArea = Vector3.Cross(ab, c - a).Length();
            return twiceArea < 1e-5f ? float.PositiveInfinity : (ab.Length() * bc.Length() * ca.Length()) / (2.0f * twiceArea);
        }

        private static float SegmentToSegmentDistance(Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2, out Vector3 c1, out Vector3 c2)
        {
            Vector3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
            float a = Vector3.Dot(d1, d1), e = Vector3.Dot(d2, d2), f = Vector3.Dot(d2, r), s, t;
            if (a <= 1e-8f && e <= 1e-8f) { s = 0f; t = 0f; }
            else if (a <= 1e-8f) { s = 0f; t = Math.Clamp(f / e, 0f, 1f); }
            else
            {
                float c = Vector3.Dot(d1, r);
                if (e <= 1e-8f) { t = 0f; s = Math.Clamp(-c / a, 0f, 1f); }
                else
                {
                    float b = Vector3.Dot(d1, d2), denom = a * e - b * b;
                    s = denom > 1e-8f ? Math.Clamp((b * f - c * e) / denom, 0f, 1f) : 0f;
                    t = (b * s + f) / e;
                    if (t < 0f) { t = 0f; s = Math.Clamp(-c / a, 0f, 1f); }
                    else if (t > 1f) { t = 1f; s = Math.Clamp((b - c) / a, 0f, 1f); }
                }
            }
            c1 = p1 + d1 * s; c2 = p2 + d2 * t;
            return Vector3.Distance(c1, c2);
        }
    }
}
