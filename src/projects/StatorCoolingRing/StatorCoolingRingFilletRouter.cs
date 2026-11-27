using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// v4.2 constructive geometry core ("valid by construction", plan B3/B4/B5/B6).
    /// Every tree edge is an explicit corner polyline whose corners are rounded with exact circular fillets of radius
    /// <c>R = λ·D ≥ λ_target·D</c> (B5); corners whose tangent lengths overlap are merged, so the bend radius is a
    /// property of the construction. Children leave every bifurcation with a fillet that starts AT the node and turns by
    /// an explicitly chosen angle, followed by a straight that covers the opening measurement window (junction template,
    /// B4). Edges follow the ring on lanes (ρ, z) whose heights are stacked bottom-up so that a far child always passes
    /// over the near subtree (gap by construction). Leaves dive straight into the vertical landing corner above the outlet.
    /// The root manifold adapts the split position and points its straight at the first outlet of each side (B3).
    /// The formulation only uses ports, lanes along a guide curve and keep-out clearance functions (AP 4.4-ready).
    /// </summary>
    public static partial class StatorCoolingRingVascularEngine
    {
        private const float RingPolygonStepRad = 4.0f * StatorCoolingRingConstants.DegToRad;
        private const float RouteSampleStepMm = 1.0f;
        private const float CoverageMarginMm = 1.6f;

        private struct FVert
        {
            public Vector3 P;
            public float R;
            public float RMin;
            public bool Keep;

            public FVert(Vector3 p, float r, float rMin, bool keep)
            {
                P = p;
                R = r;
                RMin = rMin;
                Keep = keep;
            }
        }

        /// <summary>Planning state of the constructive router (one instance per build, no shared state).</summary>
        private sealed class RoutePlan
        {
            public StatorCoolingRingParams P;
            public StatorCoolingRingTargets T = null!;
            public StatorSdfContext Sdf;
            public CrossSectionSpec Section;
            public VascularQualityLimits Q = VascularQualityLimits.Default;
            public List<MutableNode> Nodes = null!;
            public List<MutableEdge> Edges = null!;

            public int[] Side = Array.Empty<int>();
            public float[] U = Array.Empty<float>();
            public float[] Z = Array.Empty<float>();
            public float[] Rho = Array.Empty<float>();
            public float[] Top = Array.Empty<float>();
            public int[] NearEdge = Array.Empty<int>();
            public int[] FarEdge = Array.Empty<int>();
            public float[] USubMin = Array.Empty<float>();
            public float[] USubMax = Array.Empty<float>();
            public float[] ZQ = Array.Empty<float>();
            public float[] ZQMin = Array.Empty<float>();
            public float[] LeafPassEnd = Array.Empty<float>();
            public float[] UPlanned = Array.Empty<float>();
            public Vector3[] TIn = Array.Empty<Vector3>();
            public bool[] IsFront = Array.Empty<bool>();
            public bool[] Placed = Array.Empty<bool>();

            public float[] REdge = Array.Empty<float>();
            public float[] RMinEdge = Array.Empty<float>();
            public float[] RPlan = Array.Empty<float>();
            public float[] PhiFar = Array.Empty<float>();
            public float[] PhiNear = Array.Empty<float>();
            public float[] PhiReq = Array.Empty<float>();

            public float RLand;
            public float Gap;
            public float LaneRho;
            public float OverpassMargin;
            public float SplitX;
            public float ThetaEffRad;
            public bool AllEdgesFit = true;
            public int RaiseLevel;
            public float NodeSpacingScale = 1.0f;
            public float LambdaCap = float.PositiveInfinity;
            public bool StackFree;
        }

        // =====================================================================
        // Public-facing entry used by BuildVascularNetwork
        // =====================================================================

        [ThreadStatic]
        private static System.Text.StringBuilder? s_routerDebug;

        [ThreadStatic]
        private static string? s_lastJunctionInfo;

        [ThreadStatic]
        private static string? s_lastLeafMode;

        /// <summary>Diagnostics only: enables a textual dump of the last route plan on this thread.</summary>
        internal static void SetRouterDebug(bool enabled) => s_routerDebug = enabled ? new System.Text.StringBuilder() : null;

        /// <summary>Diagnostics only: the textual dump of the last route plan on this thread.</summary>
        internal static string GetRouterDebug() => s_routerDebug?.ToString() ?? string.Empty;

        private static void ConstructValidByConstructionGeometry(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf,
            int raiseLevel = 0,
            float nodeSpacingScale = 1.0f,
            float lambdaCap = float.PositiveInfinity,
            bool stackFree = false)
        {
            var plan = new RoutePlan
            {
                P = p,
                T = targets,
                Sdf = sdf,
                Section = targets.Section(p),
                Nodes = nodes,
                Edges = edges,
                RaiseLevel = raiseLevel,
                NodeSpacingScale = nodeSpacingScale,
                LambdaCap = lambdaCap,
                StackFree = stackFree
            };
            s_routerDebug?.Clear();
            InitializeRoutePlan(plan);
            ComputeLandingFloors(plan);
            EstimateInitialLaneHeights(plan);
            float[] uBot = (float[])plan.U.Clone();
            PlaceLaneNodeAngles(plan);
            LayoutLaneHeights(plan);
            // further rounds with the real lane heights (dive and climb room depend on them)
            for (int round = 0; round < 2; round++)
            {
                Array.Copy(uBot, plan.U, uBot.Length);
                PlaceLaneNodeAngles(plan);
                LayoutLaneHeights(plan);
            }
            plan.UPlanned = (float[])plan.U.Clone();
            BuildAllEdgeGeometry(plan);
            if (s_routerDebug != null)
            {
                s_routerDebug.AppendLine(System.FormattableString.Invariant($"splitX={plan.SplitX:F1} thetaEff={plan.ThetaEffRad * RadToDeg:F1} rLand={plan.RLand:F2} allFit={plan.AllEdgesFit}"));
                for (int i = 0; i < nodes.Count; i++)
                {
                    MutableNode n = nodes[i];
                    string nf = plan.NearEdge[i] >= 0 ? $"near=e{plan.NearEdge[i]}(n{edges[plan.NearEdge[i]].ChildNodeId}) far=e{plan.FarEdge[i]}(n{edges[plan.FarEdge[i]].ChildNodeId})" : "";
                    s_routerDebug.AppendLine(System.FormattableString.Invariant(
                        $"n{i} {n.Kind} out={n.OutletIndex} side={plan.Side[i]} u0={plan.UPlanned[i] * RadToDeg:F1} u={plan.U[i] * RadToDeg:F1} Z={plan.Z[i]:F1} top={plan.Top[i]:F1} zq={plan.ZQ[i]:F1} front={plan.IsFront[i]} {nf} phiF={plan.PhiFar[i] * RadToDeg:F1} phiN={plan.PhiNear[i] * RadToDeg:F1} pos=({n.Position.X:F1},{n.Position.Y:F1},{n.Position.Z:F1})"));
                }
            }
        }

        /// <summary>
        /// Deterministic tree rotation at each side head (plan B7 stage 3, applied by construction): while the head's
        /// near child is internal, <c>T(A(a1, a2), B) → T(a1, A(a2, B))</c>. Flows and Murray radii of the rotated
        /// edge are recomputed. Afterwards the side's first outlet is a direct child of the side head, which is the
        /// only arrangement that fits in front of the first outlet next to the inlet manifold.
        /// </summary>
        private static void NormalizeFrontTopology(List<MutableNode> nodes, List<MutableEdge> edges, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
        {
            if (nodes.Count < 2)
                return;
            // pre-order over all bifurcations below the split node
            var stack = new Stack<(int Node, bool IsHead)>();
            foreach (int sideEdge in nodes[1].ChildEdgeIds)
                stack.Push((edges[sideEdge].ChildNodeId, true));
            while (stack.Count > 0)
            {
                var (t, isHead) = stack.Pop();
                for (int guard = 0; guard < 16; guard++)
                {
                    MutableNode tn = nodes[t];
                    if (tn.Kind != VascularTreeNodeKind.Bifurcation || tn.ChildEdgeIds.Count != 2)
                        break;
                    int e0 = tn.ChildEdgeIds[0], e1 = tn.ChildEdgeIds[1];
                    int c0 = edges[e0].ChildNodeId, c1 = edges[e1].ChildNodeId;
                    float m0 = MinOutletProgress(nodes, edges, c0, tn.IsUpper), m1 = MinOutletProgress(nodes, edges, c1, tn.IsUpper);
                    int eTA = m0 <= m1 ? e0 : e1;
                    int eTB = m0 <= m1 ? e1 : e0;
                    int a = edges[eTA].ChildNodeId;
                    if (nodes[a].Kind != VascularTreeNodeKind.Bifurcation || nodes[a].ChildEdgeIds.Count != 2)
                        break;
                    // heads: the first outlet must hang at the head; elsewhere: no long overtaking (near subtree >= 3 outlets)
                    if (!isHead && OutletCount(nodes, edges, a) < 3)
                        break;
                    int ea0 = nodes[a].ChildEdgeIds[0], ea1 = nodes[a].ChildEdgeIds[1];
                    float n0 = MinOutletProgress(nodes, edges, edges[ea0].ChildNodeId, tn.IsUpper);
                    float n1 = MinOutletProgress(nodes, edges, edges[ea1].ChildNodeId, tn.IsUpper);
                    int eA1 = n0 <= n1 ? ea0 : ea1;
                    int eA2 = n0 <= n1 ? ea1 : ea0;

                    edges[eA1].ParentNodeId = t;
                    edges[eTB].ParentNodeId = a;
                    tn.ChildEdgeIds[tn.ChildEdgeIds.IndexOf(eTB)] = eA1;
                    nodes[a].ChildEdgeIds[nodes[a].ChildEdgeIds.IndexOf(eA1)] = eTB;
                    MutableEdge rotated = edges[eTA];
                    rotated.FlowWeight = edges[eA2].FlowWeight + edges[eTB].FlowWeight;
                    rotated.MurrayRadiusMm = ComputeMurrayRadius(rotated.FlowWeight, p, targets);
                    rotated.RequiredWallMm = EvaluateLocalWallThicknessMm(rotated.MurrayRadiusMm, targets);
                    rotated.MinBendRadiusMm = p.MinBendRadiusRatio * 2.0f * rotated.MurrayRadiusMm;
                    nodes[a].SubtreeFlow = rotated.FlowWeight;
                    nodes[a].UnwrappedAngleRad = nodes[edges[eA2].ChildNodeId].UnwrappedAngleRad;
                }
                foreach (int ce in nodes[t].ChildEdgeIds)
                {
                    int c = edges[ce].ChildNodeId;
                    if (nodes[c].Kind == VascularTreeNodeKind.Bifurcation)
                        stack.Push((c, false));
                }
            }
        }

        private static int OutletCount(List<MutableNode> nodes, List<MutableEdge> edges, int nodeId)
        {
            int count = 0;
            var stack = new Stack<int>();
            stack.Push(nodeId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                if (nodes[id].Kind == VascularTreeNodeKind.OutletTerminal) { count++; continue; }
                foreach (int ce in nodes[id].ChildEdgeIds)
                    stack.Push(edges[ce].ChildNodeId);
            }
            return count;
        }

        private static float MinOutletProgress(List<MutableNode> nodes, List<MutableEdge> edges, int nodeId, bool isUpper)
        {
            float best = float.MaxValue;
            var stack = new Stack<int>();
            stack.Push(nodeId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                MutableNode n = nodes[id];
                if (n.Kind == VascularTreeNodeKind.OutletTerminal)
                {
                    float u = isUpper ? MathF.PI - n.UnwrappedAngleRad : n.UnwrappedAngleRad + MathF.PI;
                    best = MathF.Min(best, u);
                    continue;
                }
                foreach (int ce in n.ChildEdgeIds)
                    stack.Push(edges[ce].ChildNodeId);
            }
            return best;
        }

        // =====================================================================
        // Initialization: sides, subtree ranges, near/far, radii, template angles
        // =====================================================================

        private static void InitializeRoutePlan(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            int nn = nodes.Count;
            int ne = edges.Count;
            StatorCoolingRingParams p = plan.P;
            VascularQualityLimits q = plan.Q;

            plan.Side = new int[nn];
            plan.U = new float[nn];
            plan.Z = new float[nn];
            plan.Rho = new float[nn];
            plan.Top = new float[nn];
            plan.NearEdge = new int[nn];
            plan.FarEdge = new int[nn];
            plan.USubMin = new float[nn];
            plan.USubMax = new float[nn];
            plan.ZQ = new float[nn];
            plan.ZQMin = new float[nn];
            plan.LeafPassEnd = new float[nn];
            plan.TIn = new Vector3[nn];
            plan.IsFront = new bool[nn];
            plan.Placed = new bool[nn];
            Array.Fill(plan.NearEdge, -1);
            Array.Fill(plan.FarEdge, -1);

            plan.REdge = new float[ne];
            plan.RMinEdge = new float[ne];
            plan.RPlan = new float[ne];
            plan.PhiFar = new float[nn];
            plan.PhiNear = new float[nn];
            plan.PhiReq = new float[nn];

            Array.Fill(plan.Rho, plan.T.PitchCircleRadiusMm);
            plan.RLand = plan.Sdf.RLandMm;
            plan.Gap = q.TargetMinUnbundledGapMm + 0.35f;
            plan.LaneRho = plan.T.PitchCircleRadiusMm;
            float bias = SafeClamp(p.ObstacleOverpassBias, -1.0f, 2.0f);
            plan.OverpassMargin = 0.6f + 2.4f * SafeClamp((bias + 0.4f) / 1.4f, 0f, 1.5f);

            // Effective opening (B6 intent mapping, smooth saturation into the target corridor)
            float lo = q.TargetMinBifurcationDeg + 4.0f;
            float hi = q.TargetMaxBifurcationDeg - 8.0f;
            plan.ThetaEffRad = SoftClamp(p.TargetBranchAngleDeg, lo, hi) * DegToRad;

            // Sides and progress angles
            for (int i = 0; i < nn; i++)
            {
                MutableNode n = nodes[i];
                if (i <= 1)
                {
                    plan.Side[i] = 0;
                    plan.U[i] = 0f;
                    continue;
                }
                int side = n.IsUpper ? 1 : -1;
                plan.Side[i] = side;
                float uRaw = side > 0 ? MathF.PI - n.UnwrappedAngleRad : n.UnwrappedAngleRad + MathF.PI;
                plan.U[i] = uRaw;
            }

            // Radii: fillet radius from DNA intent (never below the target corridor), planning envelope radius
            float lambdaDna = MathF.Max(q.TargetBendRadiusRatio, MathF.Min(p.MinBendRadiusRatio, plan.LambdaCap));
            float bfMax = MathF.Min(1.32f, (1.0f + 0.38f * SafeClamp(p.HydraulicBalanceGain, 0f, 1f)) *
                                           (1.0f + MathF.Abs(p.ResidualThroatTilt)));
            float sectionFactor = plan.Section.MaxRadiusFactor;
            for (int e = 0; e < ne; e++)
            {
                MutableEdge edge = edges[e];
                float d = 2.0f * MathF.Max(0.5f, edge.MurrayRadiusMm);
                plan.REdge[e] = lambdaDna * d;
                plan.RMinEdge[e] = q.TargetBendRadiusRatio * d;
                bool terminal = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                float r = edge.MurrayRadiusMm * (terminal ? bfMax : 1.0f);
                plan.RPlan[e] = r * sectionFactor;
            }

            // Subtree outlet ranges and near/far ordering (post-order via explicit stack)
            ComputeSubtreeRanges(plan, 0);
            MarkFrontChains(plan);

            // Template angles per bifurcation (far child = larger flow turns less, Murray/BOT-like split)
            for (int i = 2; i < nn; i++)
            {
                if (nodes[i].Kind != VascularTreeNodeKind.Bifurcation || plan.NearEdge[i] < 0)
                    continue;
                int nearE = plan.NearEdge[i], farE = plan.FarEdge[i];
                // Minimum opening that separates the siblings beyond the gate's crotch exemption (B6 intent mapping)
                float phiReq = RequiredCrotchOpening(plan, i, nearE, farE);
                plan.PhiReq[i] = phiReq;
                float phiNearMax = (q.TargetMaxJunctionTurnDeg - 2.0f) * DegToRad;
                float theta = MathF.Max(plan.ThetaEffRad, phiReq);
                // The trunk (far, larger flow) continues straight; the near child provides the opening.
                // Only if the requested opening exceeds the near-turn corridor does the far child turn as well.
                // BranchingAlpha intent: direct designs peel off slightly steeper (continuous, +-2 deg)
                float wAlphaPhi = SmoothStep((p.BranchingAlpha - 0.22f) / 0.73f);
                plan.PhiNear[i] = MathF.Min(theta + (wAlphaPhi - 0.5f) * 4.0f * DegToRad, phiNearMax);
                plan.PhiFar[i] = MathF.Max(0f, theta - phiNearMax);
            }
        }

        /// <summary>
        /// Smallest near-child turn (far child straight) whose fillet-plus-straight lateral offset reaches the planned
        /// envelope separation at the end of the gate's sibling crotch exemption.
        /// </summary>
        private static float RequiredCrotchOpening(RoutePlan plan, int v, int nearE, int farE)
        {
            List<MutableEdge> edges = plan.Edges;
            float ra = edges[nearE].MurrayRadiusMm, rb = edges[farE].MurrayRadiusMm;
            float wa = EvaluateLocalWallThicknessMm(ra, plan.T), wb = EvaluateLocalWallThicknessMm(rb, plan.T);
            float rMinEff = plan.P.MinBendRadiusRatio * 2.0f * MathF.Min(ra, rb);
            float crotch = MathF.Max(2.5f * (ra + rb), 1.25f * MathF.Sqrt(2.0f * rMinEff * (ra + rb + wa + wb)));
            float rIn = plan.Nodes[v].ParentEdgeId >= 0 ? edges[plan.Nodes[v].ParentEdgeId].MurrayRadiusMm : plan.T.InletRadiusMm;
            float envA = MathF.Max(plan.RPlan[nearE], rIn - 0.30f * crotch);
            float need = envA + plan.RPlan[farE] + plan.Q.MinUnbundledGapMm + 0.9f;
            float r = MathF.Max(plan.RMinEdge[nearE], MathF.Min(plan.REdge[nearE], 1e9f));
            for (float deg = 20.0f; deg <= 70.0f; deg += 1.0f)
            {
                float phi = deg * DegToRad;
                float arc = r * phi;
                float lateral = arc >= crotch
                    ? r * (1.0f - MathF.Cos(crotch / r))
                    : r * (1.0f - MathF.Cos(phi)) + (crotch - arc) * MathF.Sin(phi);
                if (lateral >= need)
                    return phi;
            }
            return 70.0f * DegToRad;
        }

        private static void ComputeSubtreeRanges(RoutePlan plan, int rootId)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            var order = new List<int>(nodes.Count);
            var stack = new Stack<int>();
            stack.Push(rootId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                order.Add(id);
                foreach (int ce in nodes[id].ChildEdgeIds)
                    stack.Push(edges[ce].ChildNodeId);
            }

            for (int k = order.Count - 1; k >= 0; k--)
            {
                int id = order[k];
                MutableNode n = nodes[id];
                if (n.Kind == VascularTreeNodeKind.OutletTerminal)
                {
                    plan.USubMin[id] = plan.U[id];
                    plan.USubMax[id] = plan.U[id];
                    continue;
                }

                float mn = float.MaxValue, mx = float.MinValue;
                foreach (int ce in n.ChildEdgeIds)
                {
                    int c = edges[ce].ChildNodeId;
                    mn = MathF.Min(mn, plan.USubMin[c]);
                    mx = MathF.Max(mx, plan.USubMax[c]);
                }
                plan.USubMin[id] = mn;
                plan.USubMax[id] = mx;

                if (id >= 2 && n.ChildEdgeIds.Count == 2)
                {
                    int e0 = n.ChildEdgeIds[0], e1 = n.ChildEdgeIds[1];
                    int c0 = edges[e0].ChildNodeId, c1 = edges[e1].ChildNodeId;
                    bool zeroNear = plan.USubMin[c0] < plan.USubMin[c1] ||
                                    (plan.USubMin[c0] == plan.USubMin[c1] && c0 < c1);
                    plan.NearEdge[id] = zeroNear ? e0 : e1;
                    plan.FarEdge[id] = zeroNear ? e1 : e0;
                }
            }
        }

        // =====================================================================
        // Landing floors (lowest admissible dive-corner height per outlet, obstacle aware)
        // =====================================================================

        private static void ComputeLandingFloors(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            StatorCoolingRingTargets t = plan.T;
            float rTerm = MathF.Max(t.OutletRadiusMm, t.OutletRadiusMm * plan.P.BaseChannelScale);
            float wall = EvaluateLocalWallThicknessMm(rTerm, t);
            float rOuter = rTerm * plan.Section.MaxRadiusFactor + wall;
            float baseZ = StatorCoolingRingConstants.OutletKneeZMm + plan.RLand + 0.6f;

            for (int i = 0; i < nodes.Count; i++)
            {
                if (nodes[i].Kind != VascularTreeNodeKind.OutletTerminal)
                    continue;
                Vector3 knee = nodes[i].Position;
                int side = plan.Side[i];
                Vector3 h = LaneTangent(side, plan.U[i]);
                float zq = baseZ;
                for (int step = 0; step < 80; step++)
                {
                    if (LandingIsClear(plan, knee, h, zq, rOuter))
                        break;
                    zq += 0.5f;
                }
                plan.ZQMin[i] = MathF.Min(zq, t.MaxTotalHeightMm - rOuter - 2.0f);
                plan.ZQ[i] = plan.ZQMin[i];
            }
        }

        private static bool LandingIsClear(RoutePlan plan, Vector3 knee, Vector3 h, float zq, float rOuter)
        {
            float need = plan.T.MinRequiredObstacleClearanceMm + 0.6f;
            float needBolt = plan.T.MinRequiredBoltClearanceMm + 0.6f;
            for (int k = 0; k <= 10; k++)
            {
                // vertical drop column
                float z = StatorCoolingRingConstants.OutletKneeZMm + 3.0f + (zq - StatorCoolingRingConstants.OutletKneeZMm - 3.0f) * k / 10f;
                Vector3 c = new(knee.X, knee.Y, z);
                if (ClearanceToFixedObstacles(plan, c, rOuter) < MathF.Min(need, needBolt))
                    return false;
                // upstream approach at the corner height (covers the landing fillet)
                Vector3 a = new Vector3(knee.X, knee.Y, zq) - (plan.RLand + 3.0f) * (k / 10f) * h;
                if (ClearanceToFixedObstacles(plan, a, rOuter) < MathF.Min(need, needBolt))
                    return false;
            }
            return true;
        }

        /// <summary>Signed clearance (mm) of a circular envelope of radius <paramref name="rOuter"/> to capsules, bolts and the SW-24 plane.</summary>
        private static float ClearanceToFixedObstacles(RoutePlan plan, Vector3 c, float rOuter)
        {
            float best = float.MaxValue;
            foreach (ObstacleCapsule cap in plan.Sdf.RawCapsules)
            {
                float d = DistancePointToSegment(c, cap.Start, cap.End) - cap.RadiusMm - rOuter;
                best = MathF.Min(best, d - (plan.T.MinRequiredObstacleClearanceMm - 2.0f));
            }
            foreach (float deg in StatorCoolingRingConstants.BoltAnglesDeg)
            {
                float rad = deg * DegToRad;
                float bx = plan.T.BoltCircleRadiusMm * MathF.Cos(rad);
                float by = plan.T.BoltCircleRadiusMm * MathF.Sin(rad);
                float dxy = MathF.Sqrt((c.X - bx) * (c.X - bx) + (c.Y - by) * (c.Y - by));
                float d = dxy - plan.T.BoltKeepOutRadiusMm - rOuter;
                best = MathF.Min(best, d - (plan.T.MinRequiredBoltClearanceMm - 2.0f));
            }
            return best;
        }

        /// <summary>First angle in [u0, u1] at which a lane at height <paramref name="z"/> violates an overpass floor (u1 if none).</summary>
        private static float FirstFloorViolation(RoutePlan plan, int side, float rho, float z, float u0, float u1, float rOuter)
        {
            int steps = Math.Max(2, (int)MathF.Ceiling((u1 - u0) / (1.0f * DegToRad)));
            for (int k = 0; k <= steps; k++)
            {
                float u = u0 + (u1 - u0) * k / steps;
                Vector3 pt = LanePoint(side, u, rho, 0f);
                if (pt.Y < 10.0f || pt.X < -40.0f || pt.X > 45.0f)
                    continue;
                if (RequiredOverpassZ(plan, pt.X, pt.Y, rOuter) > z)
                    return u;
            }
            return u1;
        }

        /// <summary>Lowest lane height at (x, y) that clears all keep-out capsules (overpass) for envelope radius <paramref name="rOuter"/>.</summary>
        private static float RequiredOverpassZ(RoutePlan plan, float x, float y, float rOuter)
        {
            float zReq = 0f;
            float need0 = plan.T.MinRequiredObstacleClearanceMm + plan.OverpassMargin + rOuter;
            foreach (ObstacleCapsule cap in plan.Sdf.RawCapsules)
            {
                float need = need0 + cap.RadiusMm;
                Vector3 s = cap.Start, e = cap.End;
                if (MathF.Abs(s.Z - e.Z) < 1e-3f)
                {
                    // horizontal capsule: closest point in XY
                    Vector2 a = new(s.X, s.Y), b = new(e.X, e.Y), pxy = new(x, y);
                    Vector2 ab = b - a;
                    float tt = ab.LengthSquared() > 1e-8f ? SafeClamp(Vector2.Dot(pxy - a, ab) / ab.LengthSquared(), 0f, 1f) : 0f;
                    float h = Vector2.Distance(pxy, a + tt * ab);
                    if (h < need)
                        zReq = MathF.Max(zReq, s.Z + MathF.Sqrt(need * need - h * h));
                }
                else
                {
                    float top = MathF.Max(s.Z, e.Z);
                    float h = MathF.Sqrt((x - s.X) * (x - s.X) + (y - s.Y) * (y - s.Y));
                    if (h < need)
                        zReq = MathF.Max(zReq, top + MathF.Sqrt(need * need - h * h));
                }
            }
            return zReq;
        }

        private static float LaneFloorOverSpan(RoutePlan plan, int side, float rho, float u0, float u1, float rOuter)
        {
            float zReq = 0f;
            if (u1 < u0)
                (u0, u1) = (u1, u0);
            int steps = Math.Max(2, (int)MathF.Ceiling((u1 - u0) / (1.0f * DegToRad)));
            for (int k = 0; k <= steps; k++)
            {
                float u = u0 + (u1 - u0) * k / steps;
                Vector3 pt = LanePoint(side, u, rho, 0f);
                if (pt.Y < 10.0f || pt.X < -40.0f || pt.X > 45.0f)
                    continue;
                zReq = MathF.Max(zReq, RequiredOverpassZ(plan, pt.X, pt.Y, rOuter));
            }
            return zReq;
        }

        // =====================================================================
        // Lane heights: bottom-up stacking (far child passes over the near subtree)
        // =====================================================================

        private static float EdgeOuter(RoutePlan plan, int edgeId)
            => plan.RPlan[edgeId] + EvaluateLocalWallThicknessMm(plan.Edges[edgeId].MurrayRadiusMm, plan.T);

        /// <summary>Rough lane heights used only for the room estimates of the node placement.</summary>
        private static void EstimateInitialLaneHeights(RoutePlan plan)
        {
            float rT = plan.T.OutletRadiusMm * plan.P.BaseChannelScale * 1.3f;
            for (int i = 0; i < plan.Nodes.Count; i++)
            {
                MutableNode n = plan.Nodes[i];
                if (n.Kind == VascularTreeNodeKind.OutletTerminal)
                {
                    plan.Z[i] = plan.ZQMin[i];
                    continue;
                }
                float rIn = n.ParentEdgeId >= 0 ? plan.Edges[n.ParentEdgeId].MurrayRadiusMm : plan.T.InletRadiusMm;
                plan.Z[i] = StatorCoolingRingConstants.OutletKneeZMm + plan.RLand + 0.6f + rT + plan.Gap + rIn;
            }
        }

        /// <summary>
        /// Lane heights by monotone constraint relaxation. Elements are tree edges with their lane and angular range.
        /// For every pair that overlaps in angle beyond the sibling crotch, the element in the far subtree of the lowest
        /// common ancestor must pass over the element in the near subtree: <c>z_hi ≥ z_lo + r_lo + r_hi + gap</c>.
        /// Floors: obstacle overpass heights and landing heights. A leaf raised over an earlier subtree remembers the
        /// angle after which it may descend (<see cref="RoutePlan.LeafPassEnd"/>).
        /// </summary>
        private static void LayoutLaneHeights(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            int nn = nodes.Count;
            for (int i = 0; i < nn; i++)
                plan.LeafPassEnd[i] = float.NegativeInfinity;

            // Euler intervals for subtree membership
            var tin = new int[nn];
            var tout = new int[nn];
            int clock = 0;
            var st = new Stack<(int Id, bool Exit)>();
            st.Push((0, false));
            while (st.Count > 0)
            {
                var (id, exit) = st.Pop();
                if (exit) { tout[id] = clock++; continue; }
                tin[id] = clock++;
                st.Push((id, true));
                foreach (int ce in nodes[id].ChildEdgeIds)
                    st.Push((edges[ce].ChildNodeId, false));
            }
            bool InSub(int root, int x) => tin[root] <= tin[x] && tout[x] <= tout[root];

            // Elements: every edge below the split node (child c carries the lane variable Z[c])
            var elems = new List<int>();
            for (int e = 0; e < edges.Count; e++)
            {
                int pNode = edges[e].ParentNodeId;
                if (pNode >= 1 && plan.Side[edges[e].ChildNodeId] != 0)
                    elems.Add(e);
            }

            float minZ = StatorCoolingRingConstants.DefaultFlangeHeightMm;
            var floor = new float[edges.Count];
            foreach (int e in elems)
            {
                int c = edges[e].ChildNodeId, pn = edges[e].ParentNodeId;
                float rOuter = EdgeOuter(plan, e);
                float u0 = pn == 1 ? 0f : plan.U[pn];
                float f = LaneFloorOverSpan(plan, plan.Side[c], plan.LaneRho, u0, plan.U[c], rOuter);
                f = MathF.Max(f, minZ + rOuter + 1.0f);
                if (nodes[c].Kind == VascularTreeNodeKind.OutletTerminal)
                    f = MathF.Max(f, plan.ZQMin[c]);
                floor[e] = f;
                plan.Z[c] = f;
            }

            // Lowest common ancestor ordering per pair (computed once)
            var pairs = new List<(int Lo, int Hi, float UEndLo)>();
            for (int i = 0; i < elems.Count; i++)
            {
                for (int j = i + 1; j < elems.Count; j++)
                {
                    int ea = elems[i], eb = elems[j];
                    int ca = edges[ea].ChildNodeId, cb = edges[eb].ChildNodeId;
                    if (plan.Side[ca] != plan.Side[cb])
                        continue;
                    // ancestor/descendant edges never run side by side
                    if (InSub(ca, cb) || InSub(cb, ca))
                        continue;
                    int pa = edges[ea].ParentNodeId, pb = edges[eb].ParentNodeId;
                    // LCA: climb from pa until it contains cb
                    int l = pa;
                    while (!InSub(l, cb))
                        l = edges[nodes[l].ParentEdgeId].ParentNodeId;
                    if (l < 2 || plan.NearEdge[l] < 0)
                        continue;
                    int nearRoot = edges[plan.NearEdge[l]].ChildNodeId;
                    bool aNear = InSub(nearRoot, ca);
                    int lo = aNear ? ea : eb, hi = aNear ? eb : ea;
                    // angular overlap beyond the crotch of the LCA
                    int loP = edges[lo].ParentNodeId, hiP = edges[hi].ParentNodeId;
                    float loStart = plan.U[loP], loEnd = plan.U[edges[lo].ChildNodeId];
                    float hiStart = plan.U[hiP], hiEnd = plan.U[edges[hi].ChildNodeId];
                    float crotchU = (2.5f * (edges[lo].MurrayRadiusMm + edges[hi].MurrayRadiusMm)) / plan.LaneRho;
                    float s0 = MathF.Max(MathF.Max(loStart, hiStart), plan.U[l] + crotchU);
                    float e0 = MathF.Min(loEnd + (plan.RPlan[lo] + plan.RPlan[hi] + plan.Gap) / plan.LaneRho, hiEnd);
                    if (e0 <= s0)
                        continue;
                    pairs.Add((lo, hi, loEnd + (plan.RPlan[lo] + plan.RPlan[hi] + plan.Gap + 3.0f) / plan.LaneRho));
                    _ = pb;
                }
            }

            for (int sweep = 0; sweep < 64; sweep++)
            {
                bool changed = false;
                foreach (var (lo, hi, uEndLo) in pairs)
                {
                    int cLo = edges[lo].ChildNodeId, cHi = edges[hi].ChildNodeId;
                    float need = plan.Z[cLo] + plan.RPlan[lo] + plan.RPlan[hi] + plan.Gap + 0.8f * plan.RaiseLevel;
                    if (plan.Z[cHi] < need - 1e-3f)
                    {
                        plan.Z[cHi] = need;
                        changed = true;
                    }
                    if (nodes[cHi].Kind == VascularTreeNodeKind.OutletTerminal)
                        plan.LeafPassEnd[cHi] = MathF.Max(plan.LeafPassEnd[cHi], uEndLo);
                }
                // a node lane must not lie below its near child's lane (the near child descends from the node);
                // a near leaf needs vertical room to turn by its template angle and cover the opening window
                for (int v = 2; v < nn; v++)
                {
                    if (nodes[v].Kind != VascularTreeNodeKind.Bifurcation || plan.NearEdge[v] < 0 || plan.IsFront[v])
                        continue;
                    int cn = edges[plan.NearEdge[v]].ChildNodeId;
                    float needV = nodes[cn].Kind == VascularTreeNodeKind.OutletTerminal
                        ? plan.ZQMin[cn] + LeafDiveDropMm(plan, v, plan.NearEdge[v])
                        : plan.Z[cn] + TemplateMinOffset(plan, plan.NearEdge[v], plan.PhiNear[v], edges[nodes[v].ParentEdgeId].MurrayRadiusMm);
                    if (plan.Z[v] < needV - 1e-3f)
                    {
                        plan.Z[v] = needV;
                        changed = true;
                    }
                }
                // front nodes sit on the inlet manifold (fixed height); their far children climb on their own edge
                for (int v = 2; v < nn; v++)
                {
                    if (plan.IsFront[v] && MathF.Abs(plan.Z[v] - StatorCoolingRingConstants.DefaultInletZMm) > 1e-3f)
                    {
                        plan.Z[v] = StatorCoolingRingConstants.DefaultInletZMm;
                    }
                }

                // climb capacity: an edge that must rise before an overpass floor starts must be able to do so
                foreach (int e in elems)
                {
                    int c = edges[e].ChildNodeId, pn = edges[e].ParentNodeId;
                    if (pn < 2 || nodes[c].Kind == VascularTreeNodeKind.OutletTerminal)
                        continue;
                    float zFrom = plan.Z[pn], zTo = plan.Z[c];
                    if (zTo <= zFrom + 0.5f)
                        continue;
                    float rIn = edges[nodes[pn].ParentEdgeId].MurrayRadiusMm;
                    float cover = MathF.Max(2.0f * rIn, 6.0f) + CoverageMarginMm + 2.0f;
                    float uStart = plan.U[pn] + cover / plan.LaneRho;
                    float uObs = FirstFloorViolation(plan, plan.Side[c], plan.LaneRho, zFrom, uStart, plan.U[c], EdgeOuter(plan, e));
                    float avail = (uObs - uStart) * plan.LaneRho - 2.0f * plan.REdge[e] * 0.36f - 2.0f;
                    float climbable = MathF.Max(0f, avail) * MathF.Tan(38.0f * DegToRad);
                    if (zTo - zFrom > climbable + 1e-3f && !plan.IsFront[pn])
                    {
                        plan.Z[pn] = zTo - climbable;
                        changed = true;
                    }
                }
                if (!changed)
                    break;
            }

            // Tops (diagnostics) and leaf lanes that never need to pass anything
            for (int i = 0; i < nn; i++)
            {
                if (nodes[i].Kind == VascularTreeNodeKind.OutletTerminal && float.IsNegativeInfinity(plan.LeafPassEnd[i]))
                    plan.Z[i] = plan.ZQMin[i];
                int pe = nodes[i].ParentEdgeId;
                plan.Top[i] = plan.Z[i] + (pe >= 0 ? plan.RPlan[pe] : 0f);
            }
        }

        private static float TemplateMinOffset(RoutePlan plan, int edgeId, float phi, float parentR)
        {
            if (phi < 0.5f * DegToRad)
                return 0f;
            float r = plan.REdge[edgeId];
            float cover = MathF.Max(2.0f * parentR, 6.0f) + CoverageMarginMm;
            float straight = MathF.Max(1.0f, cover - r * phi);
            float tt = r * MathF.Tan(0.5f * phi);
            return (2.0f * tt + straight) * MathF.Sin(phi);
        }

        private static void LayoutSubtree(RoutePlan plan, int nodeId)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            MutableNode v = nodes[nodeId];
            float minZ = StatorCoolingRingConstants.DefaultFlangeHeightMm;

            if (v.Kind == VascularTreeNodeKind.OutletTerminal)
            {
                int pe = v.ParentEdgeId;
                float rT = plan.RPlan[pe];
                plan.Z[nodeId] = plan.ZQMin[nodeId];
                plan.Top[nodeId] = plan.ZQMin[nodeId] + rT;
                return;
            }

            int nearE = plan.NearEdge[nodeId];
            int farE = plan.FarEdge[nodeId];
            int a = edges[nearE].ChildNodeId;
            int b = edges[farE].ChildNodeId;
            LayoutSubtree(plan, a);
            LayoutSubtree(plan, b);

            float rIn = v.ParentEdgeId >= 0 ? edges[v.ParentEdgeId].MurrayRadiusMm : plan.T.InletRadiusMm;
            float rFar = plan.RPlan[farE];
            float rFarOuter = EdgeOuter(plan, farE);

            // Far lane must pass over the whole near subtree (plus the planned fluid gap)
            float passZ = plan.Top[a] + plan.Gap + rFar + 0.8f * plan.RaiseLevel;
            float floorFar = LaneFloorOverSpan(plan, plan.Side[nodeId], plan.LaneRho,
                plan.U[nodeId], nodes[b].Kind == VascularTreeNodeKind.OutletTerminal ? plan.U[b] : plan.U[b], rFarOuter);
            float needFar = MathF.Max(passZ, floorFar);
            if (nodes[b].Kind == VascularTreeNodeKind.OutletTerminal)
            {
                // far leaf: travels on a lane over the near subtree, dives after it
                if (plan.Z[b] < needFar)
                {
                    plan.Z[b] = needFar;
                }
                plan.Top[b] = MathF.Max(plan.Top[b], plan.Z[b] + rFar);
            }
            else if (plan.Z[b] < needFar)
            {
                float uPassEnd = plan.USubMax[a] + (rFar + plan.RPlan[nearE] + plan.Gap + 3.0f) / plan.LaneRho;
                ShiftSubtree(plan, b, needFar - plan.Z[b], uPassEnd);
            }
            if (nodes[b].Kind == VascularTreeNodeKind.OutletTerminal)
            {
                float uPassEnd = plan.USubMax[a] + (rFar + plan.RPlan[nearE] + plan.Gap + 3.0f) / plan.LaneRho;
                plan.LeafPassEnd[b] = MathF.Max(plan.LeafPassEnd[b], uPassEnd);
            }

            float dFar = TemplateMinOffset(plan, farE, plan.PhiFar[nodeId], rIn);
            float zv = plan.Z[b] - dFar;
            if (nodes[a].Kind == VascularTreeNodeKind.OutletTerminal && plan.PhiFar[nodeId] <= 0f)
                zv = plan.Z[b];

            if (nodes[a].Kind != VascularTreeNodeKind.OutletTerminal)
            {
                float dNear = TemplateMinOffset(plan, nearE, plan.PhiNear[nodeId], rIn);
                if (zv - plan.Z[a] < dNear)
                {
                    float deficit = dNear - (zv - plan.Z[a]);
                    ShiftSubtree(plan, b, deficit, float.NegativeInfinity);
                    zv += deficit;
                }
            }

            float rInOuter = v.ParentEdgeId >= 0 ? EdgeOuter(plan, v.ParentEdgeId) : rIn + 4.0f;
            zv = MathF.Max(zv, minZ + rInOuter + 1.0f);
            if (zv > plan.Z[b])
            {
                ShiftSubtree(plan, b, zv - plan.Z[b], float.NegativeInfinity);
            }
            plan.Z[nodeId] = zv;
            plan.Top[nodeId] = MathF.Max(MathF.Max(plan.Top[a], plan.Top[b]), zv + rIn * plan.Section.MaxRadiusFactor);
        }

        /// <summary>
        /// Raises the lanes of a subtree by <paramref name="dz"/>. Internal lanes always rise (the trunk passes over);
        /// a leaf lane rises only if its branching node lies before <paramref name="uPassEnd"/> (it overlaps the region
        /// passed over) and then remembers that it may descend only after that angle.
        /// </summary>
        private static void ShiftSubtree(RoutePlan plan, int nodeId, float dz, float uPassEnd)
        {
            if (dz <= 0f)
                return;
            var stack = new Stack<int>();
            stack.Push(nodeId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                MutableNode n = plan.Nodes[id];
                if (n.Kind == VascularTreeNodeKind.OutletTerminal)
                {
                    int parentNode = plan.Edges[n.ParentEdgeId].ParentNodeId;
                    if (float.IsNegativeInfinity(uPassEnd) || plan.U[parentNode] < uPassEnd)
                    {
                        plan.Z[id] += dz;
                        plan.Top[id] += dz;
                        if (!float.IsNegativeInfinity(uPassEnd))
                            plan.LeafPassEnd[id] = MathF.Max(plan.LeafPassEnd[id], uPassEnd);
                    }
                    continue;
                }
                plan.Z[id] += dz;
                plan.Top[id] += dz;
                foreach (int ce in n.ChildEdgeIds)
                    stack.Push(plan.Edges[ce].ChildNodeId);
            }
        }

        // =====================================================================
        // Node angle placement (monotone along the side, room for templates and dives)
        // =====================================================================

        private static void PlaceLaneNodeAngles(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            float rho = plan.LaneRho;

            MarkFrontChains(plan);
            foreach (int ce in Array.Empty<int>())
            {
                int id = edges[ce].ChildNodeId;
                while (nodes[id].Kind == VascularTreeNodeKind.Bifurcation)
                {
                    plan.IsFront[id] = true;
                    int nearChild = edges[plan.NearEdge[id]].ChildNodeId;
                    if (nodes[nearChild].Kind == VascularTreeNodeKind.OutletTerminal)
                        break;
                    id = nearChild;
                }
            }

            // Pre-order traversal: clamp each lane node between its parent and its first outlet minus dive room
            var stack = new Stack<int>();
            foreach (int ce in nodes[1].ChildEdgeIds)
                stack.Push(edges[ce].ChildNodeId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                MutableNode n = nodes[id];
                if (n.Kind != VascularTreeNodeKind.Bifurcation)
                    continue;
                foreach (int ce in n.ChildEdgeIds)
                    stack.Push(edges[ce].ChildNodeId);
                if (plan.IsFront[id])
                    continue;

                int parent = edges[n.ParentEdgeId].ParentNodeId;
                float uParent = plan.U[parent];
                int nearChild = edges[plan.NearEdge[id]].ChildNodeId;
                bool nearLeaf = nodes[nearChild].Kind == VascularTreeNodeKind.OutletTerminal;
                float rInP = edges[n.ParentEdgeId].MurrayRadiusMm;
                // the parent edge may need a lane change before this node (cover window + climb at <= 38 deg)
                float dzIn = MathF.Abs(plan.Z[id] - plan.Z[parent]);
                float climb = dzIn > 0.2f ? dzIn / MathF.Tan(38.0f * DegToRad) + 2.0f * plan.REdge[n.ParentEdgeId] * 0.36f + 0.45f * plan.REdge[n.ParentEdgeId] + 4.0f : 0f;
                float lo = uParent + ((MathF.Max(2.0f * rInP, 6.0f) + 8.0f + climb) * plan.NodeSpacingScale) / rho;
                float hi = nearLeaf
                    ? plan.USubMin[id] - DiveHorizontalMm(plan, id, plan.NearEdge[id], 48.0f * DegToRad) / rho
                    : plan.USubMin[id] - LeafRoomMm(plan, id, plan.NearEdge[id]) / rho;
                // Avoid stacking: a far child's junction waits until the near sibling subtree has landed (if room allows)
                if (plan.NearEdge[parent] >= 0 && plan.FarEdge[parent] == n.ParentEdgeId)
                {
                    int sib = edges[plan.NearEdge[parent]].ChildNodeId;
                    float clear = plan.USubMax[sib] + (plan.RPlan[n.ParentEdgeId] + 3.0f * plan.T.OutletRadiusMm + plan.Gap + 2.0f) / rho;
                    // BranchingAlpha intent: direct designs (high alpha) may branch before the sibling has landed
                    // (parallel, stacked branches); bundled designs wait until it has landed
                    float wA = plan.StackFree ? 0f : SmoothStep((plan.P.BranchingAlpha - 0.22f) / 0.73f);
                    float clearEff = clear - 0.25f * wA * MathF.Max(0f, clear - lo);
                    if (clearEff <= hi)
                        lo = MathF.Max(lo, clearEff);
                }
                // BranchingAlpha intent (B6): high alpha = early junctions (direct, parallel branches),
                // low alpha = late junctions (bundled trunk); continuous inside the admissible window
                float wAlpha = SmoothStep((plan.P.BranchingAlpha - 0.22f) / 0.73f);
                float u = lo <= hi ? hi + wAlpha * (lo - hi) : hi;
                if (nearLeaf)
                {
                    // Avoid the dead zone between "direct dive" and "S descent + landing lane"
                    float hD = DiveHorizontalMm(plan, id, plan.NearEdge[id], MathF.Max(plan.PhiNear[id], 20.0f * DegToRad));
                    float hS = LeafLaneRoomMm(plan, id, plan.NearEdge[id]);
                    float uk = plan.U[nearChild];
                    float room = (uk - u) * rho;
                    float uDive = uk - hD / rho;
                    float uLane = uk - hS / rho;
                    if (room < hD)
                        u = uDive;
                    else if (room < hS)
                        u = (wAlpha > 0.5f && uLane >= lo) ? uLane : uDive;
                }
                // hard minimum distance to the parent junction: beyond the parent's sibling crotch zone
                if (plan.NearEdge[parent] >= 0)
                {
                    float rn = edges[plan.NearEdge[parent]].MurrayRadiusMm, rf = edges[plan.FarEdge[parent]].MurrayRadiusMm;
                    float minSep = MathF.Max(8.0f, 1.5f * (rn + rf)) * plan.NodeSpacingScale;
                    u = MathF.Max(u, uParent + minSep / rho);
                }
                plan.U[id] = u;
            }
        }

        /// <summary>Vertical drop a near leaf needs so that its dive straight (at the template turn) covers the opening window.</summary>
        private static float LeafDiveDropMm(RoutePlan plan, int v, int leafEdge)
        {
            float phi = MathF.Max(plan.PhiNear[v], 20.0f * DegToRad);
            float r = MathF.Max(plan.RMinEdge[leafEdge], plan.REdge[leafEdge]);
            float rIn = plan.Nodes[v].ParentEdgeId >= 0 ? plan.Edges[plan.Nodes[v].ParentEdgeId].MurrayRadiusMm : plan.T.InletRadiusMm;
            float cover = MathF.Max(2.0f * rIn, 6.0f) + CoverageMarginMm;
            float rq = MathF.Max(plan.RLand, plan.RMinEdge[leafEdge]);
            float tq = rq * MathF.Tan(0.5f * (0.5f * MathF.PI - phi));
            float straight = MathF.Max(cover - r * phi, 1.0f) + tq + 1.0f;
            return (r * MathF.Tan(0.5f * phi) + straight) * MathF.Sin(phi);
        }

        private static void MarkFrontChains(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            foreach (int ce in nodes[1].ChildEdgeIds)
            {
                int id = edges[ce].ChildNodeId;
                while (nodes[id].Kind == VascularTreeNodeKind.Bifurcation)
                {
                    plan.IsFront[id] = true;
                    int nearChild = edges[plan.NearEdge[id]].ChildNodeId;
                    if (nodes[nearChild].Kind == VascularTreeNodeKind.OutletTerminal)
                        break;
                    id = nearChild;
                }
            }
        }

        /// <summary>Horizontal distance a leaf needs for a direct dive with turn <paramref name="phi"/> from its node lane to the landing corner.</summary>
        private static float DiveHorizontalMm(RoutePlan plan, int v, int leafEdge, float phi)
        {
            int k = plan.Edges[leafEdge].ChildNodeId;
            float r = MathF.Max(plan.RMinEdge[leafEdge], plan.REdge[leafEdge]);
            float t1 = r * MathF.Tan(0.5f * phi);
            float dz = MathF.Max(1.0f, plan.Z[v] - plan.ZQMin[k]);
            return t1 + dz / MathF.Tan(phi);
        }

        /// <summary>Along-track room a near leaf needs for the S descent at its turn, the landing lane and the landing corner.</summary>
        private static float LeafLaneRoomMm(RoutePlan plan, int v, int leafEdge)
        {
            float phi = MathF.Max(plan.PhiNear[v], 20.0f * DegToRad);
            float r = MathF.Max(plan.RMinEdge[leafEdge], plan.REdge[leafEdge]);
            float rq = MathF.Max(plan.RLand, plan.RMinEdge[leafEdge]);
            return DiveHorizontalMm(plan, v, leafEdge, phi) + r * MathF.Tan(0.5f * phi) + rq + 3.0f;
        }

        /// <summary>Along-track room a near child needs from its node to its first outlet (S descent + landing corner).</summary>
        private static float LeafRoomMm(RoutePlan plan, int v, int nearEdge)
        {
            int c = plan.Edges[nearEdge].ChildNodeId;
            float phi = MathF.Max(plan.PhiNear[v], 20.0f * DegToRad);
            float r = plan.REdge[nearEdge];
            float zTarget = plan.Nodes[c].Kind == VascularTreeNodeKind.OutletTerminal ? plan.ZQMin[c] : plan.Z[c];
            float dz = MathF.Max(0f, plan.Z[v] - zTarget);
            float sLen = dz / MathF.Tan(phi) + 2.0f * r * MathF.Tan(0.5f * phi) + 2.0f;
            float landing = MathF.Max(plan.RLand, plan.RMinEdge[nearEdge]) + 3.0f;
            return plan.Nodes[c].Kind == VascularTreeNodeKind.OutletTerminal ? sLen + landing : sLen + 6.0f;
        }

        private static float DiveRoomMm(RoutePlan plan, float zNode, int nearChild)
        {
            MutableNode c = plan.Nodes[nearChild];
            float zTarget = c.Kind == VascularTreeNodeKind.OutletTerminal ? plan.ZQ[nearChild] : plan.Z[nearChild];
            float dz = MathF.Max(0f, zNode - zTarget);
            const float TanGamma = 0.70f; // ~35 deg nominal dive
            return 8.0f + dz / TanGamma + plan.RLand;
        }

        // =====================================================================
        // Edge construction (top-down)
        // =====================================================================

        private static void BuildAllEdgeGeometry(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;

            // Root edge and split node (adaptive split position, B3)
            ChooseManifoldAndBuildFront(plan);

            // Remaining nodes top-down
            var queue = new Queue<int>();
            for (int i = 0; i < nodes.Count; i++)
            {
                if (nodes[i].Kind == VascularTreeNodeKind.Bifurcation && i >= 2 && plan.Placed[i])
                    queue.Enqueue(i);
            }
            var done = new bool[nodes.Count];
            while (queue.Count > 0)
            {
                int v = queue.Dequeue();
                if (done[v])
                    continue;
                done[v] = true;
                BuildChildrenOfNode(plan, v);
                foreach (int ce in nodes[v].ChildEdgeIds)
                {
                    int c = edges[ce].ChildNodeId;
                    if (nodes[c].Kind == VascularTreeNodeKind.Bifurcation && plan.Placed[c] && !done[c])
                        queue.Enqueue(c);
                }
            }

            foreach (MutableEdge e in edges)
            {
                if (e.Points.Count < 2)
                {
                    // Defensive: never leave an edge empty (straight connection, flagged by the gates if poor)
                    e.Points = new List<Vector3> { nodes[e.ParentNodeId].Position, nodes[e.ChildNodeId].Position };
                    plan.AllEdgesFit = false;
                }
                e.InitialLengthMm = MathF.Max(1.0f, ComputePolylineLength(e.Points));
                InitializeEdgeRadiiAndFades(e, nodes, edges, plan.T);
            }
        }

        private static void ChooseManifoldAndBuildFront(RoutePlan plan)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            float[] candidates = { -86.2f, -87.5f, -85.0f, -84.0f, -83.0f, -82.0f, -80.5f, -79.0f, -77.5f, -76.0f, -74.0f, -72.0f };

            float bestScore = float.MaxValue;
            float bestX = candidates[0];
            foreach (float xs in candidates)
            {
                float score = EvaluateManifoldCandidate(plan, xs);
                if (score < bestScore - 1e-4f)
                {
                    bestScore = score;
                    bestX = xs;
                }
                if (score <= 0f)
                    break;
            }

            plan.SplitX = bestX;
            BuildManifold(plan, bestX, commit: true);
        }

        private static float EvaluateManifoldCandidate(RoutePlan plan, float xs)
        {
            // Dry run on cloned positions: score = sum of shortfalls (0 = all local constraints met)
            return BuildManifold(plan, xs, commit: false);
        }

        /// <summary>
        /// Builds root edge, split node, both side trunks and the front chains. Returns a non-negative shortfall score
        /// (0 = every local manifold constraint is met). With <paramref name="commit"/> = false nothing is written.
        /// </summary>
        private static float BuildManifold(RoutePlan plan, float xs, bool commit)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            float zIn = StatorCoolingRingConstants.DefaultInletZMm;
            Vector3 p0 = new(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, zIn);
            Vector3 p1 = new(xs, 0f, zIn);
            float shortfall = 0f;

            MutableEdge root = edges[nodes[1].ParentEdgeId];
            float rRoot = root.MurrayRadiusMm;
            float dsRoot = MathF.Max(2.0f * rRoot, 6.0f);

            // hex/back-wall clearance of the split region (inlet coaxial root is exempt in the gate)
            if (commit)
            {
                nodes[1].Position = p1;
                nodes[1].Tangent = Vector3.UnitX;
                plan.TIn[1] = Vector3.UnitX;
                root.Points = SampleStraight(p0, p1, RouteSampleStepMm);
            }

            // Opening at the split: both trunks turn horizontally away from the inlet axis
            var sideEdges = new List<int>(2);
            foreach (int ce in nodes[1].ChildEdgeIds)
                sideEdges.Add(ce);

            float totalOpening = 0f;
            float flowSum = 0f;
            foreach (int ce in sideEdges)
                flowSum += edges[ce].FlowWeight;

            foreach (int ce in sideEdges)
            {
                MutableEdge trunk = edges[ce];
                int top = trunk.ChildNodeId;
                int side = plan.Side[top] != 0 ? plan.Side[top] : (nodes[top].IsUpper ? 1 : -1);

                // First outlet of this side
                int firstLeaf = FindFirstLeaf(plan, top);
                Vector3 knee = nodes[firstLeaf].Position;
                float headingToOutlet = MathF.Atan2(MathF.Abs(knee.Y), knee.X - xs);

                // Heading: straight at the first outlet (the front leaf then dives straight ahead), limited so that the
                // split opening stays inside the target corridor (B3/B4)
                float maxHalf = 0.5f * (plan.Q.TargetMaxBifurcationDeg - 1.0f) * DegToRad;
                // UpperLowerSplitBias also tilts the manifold asymmetrically (continuous intent, B6)
                float biasTilt = side * 4.0f * DegToRad * SafeClamp(plan.P.UpperLowerSplitBias, -1f, 1f);
                float phi = SafeClamp(SafeClamp(headingToOutlet, 22.0f * DegToRad, maxHalf) + biasTilt, 20.0f * DegToRad, maxHalf + 4.0f * DegToRad);
                totalOpening += phi;

                float r = plan.REdge[ce];
                float rMin = plan.RMinEdge[ce];
                // coverage of the split measurement window on the trunk straight
                float rFit = (dsRoot - CoverageMarginMm) / MathF.Max(1e-3f, phi);
                float rUse = MathF.Max(rMin, MathF.Min(r, rFit));
                if (rUse * phi > dsRoot - 0.5f)
                    shortfall += rUse * phi - (dsRoot - 0.5f);

                Vector3 d = new(MathF.Cos(phi), side * MathF.Sin(phi), 0f);
                float t1 = rUse * MathF.Tan(0.5f * phi);
                Vector3 v1 = p1 + t1 * Vector3.UnitX;

                // Front chain along the manifold straight
                var chain = new List<int>();
                int id = top;
                while (nodes[id].Kind == VascularTreeNodeKind.Bifurcation && plan.IsFront[id])
                {
                    chain.Add(id);
                    id = edges[plan.NearEdge[id]].ChildNodeId;
                }

                float lineToKnee = Vector3.Dot(new Vector3(knee.X, knee.Y, zIn) - v1, d);
                float s0Cover = t1 + MathF.Max(dsRoot + CoverageMarginMm - rUse * phi, 1.5f) + 1.0f;

                // Window for the front nodes: far enough from the opposite trunk, close enough for the front leaf dive
                float rFrontChild = 0f;
                if (chain.Count > 0)
                {
                    foreach (int fe in nodes[chain[0]].ChildEdgeIds)
                        rFrontChild = MathF.Max(rFrontChild, plan.RPlan[fe]);
                }
                float phiOther = phi;
                float s0Sep = FrontSeparationS(plan, p0, p1, v1, d, side, phiOther, rRoot, rFrontChild, trunk.MurrayRadiusMm);
                float s0 = MathF.Max(s0Cover, s0Sep * plan.NodeSpacingScale);
                float spacing = 10.0f * plan.NodeSpacingScale;
                float hDiveFront = 12.0f;
                if (chain.Count > 0)
                {
                    int lastFront = chain[^1];
                    int leafEdge = plan.NearEdge[lastFront];
                    float phiLeaf = MathF.Max(plan.PhiNear[lastFront], 38.0f * DegToRad);
                    float rLeaf = MathF.Max(plan.RMinEdge[leafEdge], plan.REdge[leafEdge]);
                    float dzLeaf = MathF.Max(1.0f, zIn - plan.ZQMin[firstLeaf]);
                    hDiveFront = rLeaf * MathF.Tan(0.5f * phiLeaf) + dzLeaf / MathF.Tan(phiLeaf) + 1.0f;
                }
                float sMax = lineToKnee - hDiveFront;
                var sNodes = new float[chain.Count];
                for (int j = 0; j < chain.Count; j++)
                {
                    float sj = s0 + j * spacing;
                    if (j == chain.Count - 1 && sj > sMax)
                        shortfall += 2.0f * (sj - sMax);
                    // prefer the dive-optimal position when the window allows it
                    if (j == chain.Count - 1 && sMax > sj)
                        sj = MathF.Min(sMax, sj + 0.35f * (sMax - sj));
                    sNodes[j] = sj;
                }

                // SW-24 back wall and inner-wall sanity of the front nodes
                for (int j = 0; j < chain.Count; j++)
                {
                    Vector3 pj = v1 + sNodes[j] * d;
                    float rho = MathF.Sqrt(pj.X * pj.X + pj.Y * pj.Y);
                    float rOuter = EdgeOuter(plan, ce);
                    if (rho - rOuter < plan.T.MinInnerRadiusMm + 1.0f)
                        shortfall += plan.T.MinInnerRadiusMm + 1.0f - (rho - rOuter);
                }

                if (!commit)
                    continue;

                // Commit trunk edge (split -> first front node) and front-chain straights
                if (chain.Count == 0)
                {
                    // side with a single outlet: trunk dives directly
                    BuildLeafEdge(plan, ce, p1 + t1 * Vector3.UnitX - t1 * Vector3.UnitX, Vector3.UnitX, rUse);
                    continue;
                }

                Vector3 pTop = v1 + sNodes[0] * d;
                pTop.Z = zIn;
                var verts = new List<FVert>
                {
                    new(p1, rUse, rMin, true),
                    new(v1, rUse, rMin, true),
                    new(pTop, rUse, rMin, true)
                };
                trunk.Points = FilletToPoints(plan, verts);

                for (int j = 0; j < chain.Count; j++)
                {
                    int nid = chain[j];
                    Vector3 pj = v1 + sNodes[j] * d;
                    pj.Z = zIn;
                    nodes[nid].Position = pj;
                    nodes[nid].Tangent = d;
                    plan.TIn[nid] = d;
                    plan.Placed[nid] = true;
                    float th = MathF.Atan2(pj.Y, pj.X);
                    plan.U[nid] = side > 0 ? MathF.PI - th : th + MathF.PI;
                    if (plan.U[nid] < 0f) plan.U[nid] = 0f;
                    plan.Z[nid] = zIn;

                    if (j + 1 < chain.Count)
                    {
                        int nearE = plan.NearEdge[nid];
                        Vector3 pn = v1 + sNodes[j + 1] * d;
                        pn.Z = zIn;
                        edges[nearE].Points = SampleStraight(pj, pn, RouteSampleStepMm);
                    }
                }
            }

            if (sideEdges.Count == 2)
            {
                float open = totalOpening * RadToDeg;
                if (open > plan.Q.TargetMaxBifurcationDeg)
                    shortfall += open - plan.Q.TargetMaxBifurcationDeg;
                if (open < plan.Q.TargetMinBifurcationDeg)
                    shortfall += plan.Q.TargetMinBifurcationDeg - open;
            }

            float hexClear = (xs - (rRoot + EvaluateLocalWallThicknessMm(rRoot, plan.T)) * plan.Section.MaxRadiusFactor) - StatorCoolingRingConstants.HexBackXMm;
            if (hexClear < plan.T.MinRequiredObstacleClearanceMm + 0.5f)
                shortfall += 25.0f * (plan.T.MinRequiredObstacleClearanceMm + 0.5f - hexClear);

            return shortfall;
        }

        /// <summary>
        /// Smallest distance along the manifold straight at which a front node's children keep the planned fluid gap to
        /// the opposite side trunk (mirror image) and to the root edge.
        /// </summary>
        private static float FrontSeparationS(RoutePlan plan, Vector3 p0, Vector3 p1, Vector3 v1, Vector3 d, int side,
            float phiOther, float rRoot, float rChild, float rTrunk)
        {
            Vector3 dOther = new(MathF.Cos(phiOther), -side * MathF.Sin(phiOther), 0f);
            Vector3 v1Other = new(v1.X, -v1.Y, v1.Z);
            float need = plan.Q.MinUnbundledGapMm + 0.8f;
            for (float sCand = 4.0f; sCand <= 40.0f; sCand += 0.5f)
            {
                Vector3 f = v1 + sCand * d;
                bool ok = true;
                // root edge (coaxial, radius rRoot)
                float dRoot = DistancePointToSegment(f, p0, p1) - rRoot - rChild;
                if (dRoot < need) ok = false;
                for (float so = 0f; ok && so <= sCand + 14.0f; so += 1.0f)
                {
                    Vector3 o = so <= 0f ? p1 : v1Other + so * dOther;
                    float rO = MathF.Max(rTrunk, rRoot - 0.30f * so);
                    if (Vector3.Distance(f, o) - rO - rChild < need)
                        ok = false;
                }
                if (ok)
                    return sCand;
            }
            return 40.0f;
        }

        private static int FindFirstLeaf(RoutePlan plan, int nodeId)
        {
            int id = nodeId;
            while (plan.Nodes[id].Kind == VascularTreeNodeKind.Bifurcation)
                id = plan.Edges[plan.NearEdge[id]].ChildNodeId;
            return id;
        }

        private static void BuildChildrenOfNode(RoutePlan plan, int v)
        {
            List<MutableNode> nodes = plan.Nodes;
            List<MutableEdge> edges = plan.Edges;
            MutableNode node = nodes[v];
            if (node.ChildEdgeIds.Count < 2 || plan.NearEdge[v] < 0)
                return;

            int nearE = plan.NearEdge[v];
            int farE = plan.FarEdge[v];
            int a = edges[nearE].ChildNodeId;
            int b = edges[farE].ChildNodeId;
            Vector3 pv = node.Position;
            Vector3 tIn = plan.TIn[v];
            float rIn = node.ParentEdgeId >= 0 ? edges[node.ParentEdgeId].MurrayRadiusMm : plan.T.InletRadiusMm;
            bool nearIsLeaf = nodes[a].Kind == VascularTreeNodeKind.OutletTerminal;
            bool farIsLeaf = nodes[b].Kind == VascularTreeNodeKind.OutletTerminal;
            bool nearPrebuilt = plan.IsFront[v] && !nearIsLeaf; // front chain straight already committed
            float uBNominal = plan.U[b];

            float phiFar0 = plan.PhiFar[v];
            float phiNear0 = plan.PhiNear[v];
            VascularQualityLimits q = plan.Q;
            float bestScore = float.MaxValue;
            float bestPhiFar = phiFar0, bestPhiNear = phiNear0;

            int attempts = plan.IsFront[v] ? 8 : 6;
            for (int attempt = 0; attempt < attempts; attempt++)
            {
                float boost = attempt * 3.5f * DegToRad;
                float phiFar = plan.IsFront[v]
                    ? MathF.Min(36.0f + 2.0f * attempt, 48.0f) * DegToRad
                    : MathF.Min(phiFar0 + 0.5f * boost, 26.0f * DegToRad);
                float phiNear = MathF.Min(phiNear0 + (plan.IsFront[v] ? 0.5f * boost : boost), (q.TargetMaxJunctionTurnDeg - 4.0f) * DegToRad);
                plan.PhiFar[v] = phiFar;
                plan.PhiNear[v] = phiNear;
                plan.U[b] = uBNominal;

                BuildOneChild(plan, v, farE, farIsLeaf, isFar: true, pv, tIn, rIn, a);
                if (!nearPrebuilt)
                    BuildOneChild(plan, v, nearE, nearIsLeaf, isFar: false, pv, tIn, rIn, a);

                float score = ScoreJunction(plan, v, nearE, farE, rIn);
                if (s_routerDebug != null)
                    s_routerDebug.AppendLine(System.FormattableString.Invariant($"  junction n{v} attempt {attempt}: score={score:F2} phiF={phiFar * RadToDeg:F1} phiN={phiNear * RadToDeg:F1} req={plan.PhiReq[v] * RadToDeg:F1} {s_lastJunctionInfo}"));
                if (score < bestScore - 1e-4f)
                {
                    bestScore = score;
                    bestPhiFar = phiFar;
                    bestPhiNear = phiNear;
                }
                if (score <= 0f)
                    return;
            }

            plan.PhiFar[v] = bestPhiFar;
            plan.PhiNear[v] = bestPhiNear;
            plan.U[b] = uBNominal;
            BuildOneChild(plan, v, farE, farIsLeaf, isFar: true, pv, tIn, rIn, a);
            if (!nearPrebuilt)
                BuildOneChild(plan, v, nearE, nearIsLeaf, isFar: false, pv, tIn, rIn, a);
        }

        private static void BuildOneChild(RoutePlan plan, int v, int edgeId, bool isLeaf, bool isFar,
            Vector3 pv, Vector3 tIn, float rIn, int nearSubtreeNode)
        {
            if (isLeaf)
            {
                BuildLeaf(plan, v, edgeId, isFar, pv, tIn, rIn, nearSubtreeNode);
                return;
            }
            if (plan.IsFront[v] && isFar)
                BuildFrontFarChild(plan, v, edgeId, pv, tIn, rIn);
            else
                BuildLaneChild(plan, v, edgeId, pv, tIn, rIn, isFar ? plan.PhiFar[v] : plan.PhiNear[v]);
        }

        /// <summary>
        /// Shortfall score of a junction measured with the gate definitions (0 = opening, turns and sibling gap
        /// beyond the crotch zone all inside the target corridors).
        /// </summary>
        private static float ScoreJunction(RoutePlan plan, int v, int nearE, int farE, float rIn)
        {
            List<MutableEdge> edges = plan.Edges;
            VascularQualityLimits q = plan.Q;
            List<Vector3> pa = edges[nearE].Points, pb = edges[farE].Points;
            if (pa.Count < 2 || pb.Count < 2)
                return 1e3f;
            float[] arcA = Arcs(pa), arcB = Arcs(pb);
            float lA = arcA[^1], lB = arcB[^1];
            float lLand = 0.5f * MathF.PI * plan.RLand;
            float DeltaS(float len, bool term) => term
                ? MathF.Min(MathF.Max(2.0f * rIn, 6.0f), MathF.Max(3.0f, len - lLand - 2.0f))
                : MathF.Min(0.45f * len, MathF.Max(2.0f * rIn, 6.0f));
            bool termA = plan.Nodes[edges[nearE].ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
            bool termB = plan.Nodes[edges[farE].ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
            Vector3 dA = EstimateDirectionAtArcLength(pa, arcA, DeltaS(lA, termA));
            Vector3 dB = EstimateDirectionAtArcLength(pb, arcB, DeltaS(lB, termB));
            Vector3 tIn = plan.TIn[v];
            float open = MathF.Acos(SafeClamp(Vector3.Dot(dA, dB), -1f, 1f)) * RadToDeg;
            float turnA = MathF.Acos(SafeClamp(Vector3.Dot(tIn, dA), -1f, 1f)) * RadToDeg;
            float turnB = MathF.Acos(SafeClamp(Vector3.Dot(tIn, dB), -1f, 1f)) * RadToDeg;

            float score = 0f;
            if (open < q.TargetMinBifurcationDeg) score += q.TargetMinBifurcationDeg - open;
            if (open > q.TargetMaxBifurcationDeg) score += open - q.TargetMaxBifurcationDeg;
            if (turnA > q.TargetMaxJunctionTurnDeg) score += turnA - q.TargetMaxJunctionTurnDeg;
            if (turnB > q.TargetMaxJunctionTurnDeg) score += turnB - q.TargetMaxJunctionTurnDeg;

            // sibling gap beyond the crotch exemption (gate definition), with planned radius envelopes
            float ra = edges[nearE].MurrayRadiusMm, rb = edges[farE].MurrayRadiusMm;
            float wa = EvaluateLocalWallThicknessMm(ra, plan.T), wb = EvaluateLocalWallThicknessMm(rb, plan.T);
            float rMinEff = plan.P.MinBendRadiusRatio * 2.0f * MathF.Min(ra, rb);
            float crotch = MathF.Max(2.5f * (ra + rb), 1.25f * MathF.Sqrt(2.0f * rMinEff * (ra + rb + wa + wb)));
            float rpa = plan.RPlan[nearE], rpb = plan.RPlan[farE];
            float minGap = float.MaxValue;
            float horizon = crotch + 40.0f;
            for (int i = 0; i < pa.Count; i += 2)
            {
                if (arcA[i] > horizon) break;
                float envA = MathF.Max(rpa, rIn - 0.30f * arcA[i]);
                for (int j = 0; j < pb.Count; j += 2)
                {
                    if (arcB[j] > horizon) break;
                    if (MathF.Max(arcA[i], arcB[j]) <= crotch) continue;
                    float envB = MathF.Max(rpb, rIn - 0.30f * arcB[j]);
                    float g = Vector3.Distance(pa[i], pb[j]) - envA - envB;
                    if (g < minGap) minGap = g;
                }
            }
            float gapTarget = q.MinUnbundledGapMm + 0.9f;
            if (minGap < gapTarget) score += 3.0f * (gapTarget - minGap);
            if (s_routerDebug != null)
                s_lastJunctionInfo = System.FormattableString.Invariant($"open={open:F1} turnN={turnA:F1} turnF={turnB:F1} crotch={crotch:F1} minGap={minGap:F2} leafMode={s_lastLeafMode}");
            return score;
        }

        private static float[] Arcs(IReadOnlyList<Vector3> pts)
        {
            var arcs = new float[pts.Count];
            for (int k = 1; k < pts.Count; k++)
                arcs[k] = arcs[k - 1] + Vector3.Distance(pts[k], pts[k - 1]);
            return arcs;
        }

        /// <summary>
        /// Far child of a front node: one template corner turns the manifold heading by φ such that the following
        /// straight runs tangentially onto a lane circle ρ_f (the side trunk lane); the height change to the lane is
        /// taken on that straight. ρ_f is inherited by the whole far subtree.
        /// </summary>
        private static void BuildFrontFarChild(RoutePlan plan, int v, int edgeId, Vector3 pv, Vector3 tIn, float rIn)
        {
            if (s_routerDebug != null) s_currentEdgeTag = "frontFar e" + edgeId;
            MutableEdge e = plan.Edges[edgeId];
            int c = e.ChildNodeId;
            int side = plan.Side[c] != 0 ? plan.Side[c] : plan.Side[v];
            float r = plan.REdge[edgeId], rMin = plan.RMinEdge[edgeId];
            float zLane = plan.Z[c];
            float cover = MathF.Max(2.0f * rIn, 6.0f) + CoverageMarginMm;
            float rOuter = EdgeOuter(plan, edgeId);
            float rhoMin = plan.T.MinInnerRadiusMm + rOuter + 1.5f;
            float rhoMax = plan.T.BoltCircleRadiusMm - plan.T.BoltKeepOutRadiusMm - plan.T.MinRequiredBoltClearanceMm - rOuter - 1.0f;
            // BranchingAlpha intent also sets the side-trunk lane radius: bundled trunks hug the outlets (pitch circle),
            // direct designs run their trunk further inside (continuous, B6)
            float wAlphaRho = SmoothStep((plan.P.BranchingAlpha - 0.22f) / 0.73f);
            float rhoWish = plan.T.PitchCircleRadiusMm - 1.0f - 3.0f * wAlphaRho;
            float rhoPref = rhoMin <= rhoMax ? SafeClamp(rhoWish, rhoMin, rhoMax) : 0.5f * (rhoMin + rhoMax);

            // Search the template angle: tangent lane radius closest to the preferred lane, straight long enough
            Vector3 up = Vector3.UnitZ;
            Vector3 leftAxis = Vector3.Normalize(Vector3.Cross(up, tIn)) * (side > 0 ? 1f : -1f);
            float bestCost = float.MaxValue;
            float phiPref = plan.PhiFar[v] > 0f ? plan.PhiFar[v] * RadToDeg : 34.0f;
            float bestPhi = 30.0f * DegToRad, bestRho = rhoPref, bestRUse = r;
            Vector3 bestC1 = pv, bestE = pv;
            for (float deg = 18.0f; deg <= plan.Q.TargetMaxJunctionTurnDeg - 2.0f; deg += 1.0f)
            {
                float phi = deg * DegToRad;
                float rUse = MathF.Max(rMin, MathF.Min(r, (cover - 2.5f) / phi));
                float t1 = rUse * MathF.Tan(0.5f * phi);
                Vector3 c1 = pv + t1 * tIn;
                Vector3 h = MathF.Cos(phi) * tIn + MathF.Sin(phi) * leftAxis;
                h.Z = 0f;
                h = Vector3.Normalize(h);
                // foot of the perpendicular from the axis onto the line (c1, h) in XY
                Vector2 c1xy = new(c1.X, c1.Y), hxy = new(h.X, h.Y);
                float along = -Vector2.Dot(c1xy, hxy);
                Vector2 foot = c1xy + along * hxy;
                float rhoF = foot.Length();
                if (along < t1 + 2.0f)
                    continue;
                float cost = 0.25f * MathF.Abs(rhoF - rhoPref) + (rhoF < rhoMin ? 50f + 10f * (rhoMin - rhoF) : 0f)
                             + (rhoF > rhoMax ? 50f + 10f * (rhoF - rhoMax) : 0f) + 0.3f * MathF.Abs(deg - phiPref)
                             + 0.25f * along;
                if (cost < bestCost)
                {
                    bestCost = cost;
                    bestPhi = phi;
                    bestRho = rhoF;
                    bestRUse = rUse;
                    bestC1 = c1;
                    bestE = new Vector3(foot.X, foot.Y, zLane);
                }
            }

            float thE = MathF.Atan2(bestE.Y, bestE.X);
            float uE = side > 0 ? MathF.PI - thE : thE + MathF.PI;
            if (uE < plan.U[v]) uE += 2.0f * MathF.PI;
            SetSubtreeRho(plan, c, bestRho);

            var verts = new List<FVert>
            {
                new(pv, bestRUse, rMin, true),
                new(bestC1, bestRUse, rMin, true),
                new(bestE, r, rMin, false)
            };
            FinishEdgeOnLane(plan, edgeId, verts, side, bestRho, zLane, uE, r, rMin);
        }

        private static void SetSubtreeRho(RoutePlan plan, int nodeId, float rho)
        {
            var stack = new Stack<int>();
            stack.Push(nodeId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                if (plan.Nodes[id].Kind == VascularTreeNodeKind.OutletTerminal)
                    continue;
                plan.Rho[id] = rho;
                foreach (int ce in plan.Nodes[id].ChildEdgeIds)
                    stack.Push(plan.Edges[ce].ChildNodeId);
            }
        }

        /// <summary>Lane child of an internal node: template S from the node lane to the child lane, then lane polygon.</summary>
        private static void BuildLaneChild(RoutePlan plan, int v, int edgeId, Vector3 pv, Vector3 tIn, float rIn, float phiT)
        {
            if (s_routerDebug != null) s_currentEdgeTag = System.FormattableString.Invariant($"lane{(plan.Z[plan.Edges[edgeId].ChildNodeId] > pv.Z + 0.2f ? "UP" : plan.Z[plan.Edges[edgeId].ChildNodeId] < pv.Z - 0.2f ? "DOWN" : "FLAT")}{(phiT > 2.0f * DegToRad ? "T" : "")} e{edgeId}");
            MutableEdge e = plan.Edges[edgeId];
            int c = e.ChildNodeId;
            int side = plan.Side[c];
            float r = plan.REdge[edgeId], rMin = plan.RMinEdge[edgeId];
            float rho = plan.Rho[c];
            float zLane = plan.Z[c];
            float cover = MathF.Max(2.0f * rIn, 6.0f) + CoverageMarginMm;
            var verts = new List<FVert> { new(pv, r, rMin, true) };
            float uCur = plan.U[v];

            float dz = zLane - pv.Z;
            bool needsTransition = MathF.Abs(dz) > 0.15f || MathF.Abs(MathF.Sqrt(pv.X * pv.X + pv.Y * pv.Y) - rho) > 0.15f;
            if (needsTransition && phiT < 2.0f * DegToRad)
            {
                // Trunk continues straight through the opening window, then changes lane; the slope is chosen so that
                // the change completes before the child node (and before any overpass floor on the way)
                float uChange = uCur + (cover + 2.0f) / rho;
                if (dz < 0f && plan.NearEdge[v] >= 0)
                {
                    int nearC = plan.Edges[plan.NearEdge[v]].ChildNodeId;
                    float uLanded = plan.USubMax[nearC] + (plan.RPlan[edgeId] + plan.RPlan[plan.NearEdge[v]] + plan.Gap + 2.0f) / rho;
                    uChange = MathF.Max(uChange, uLanded);
                }
                // not enough room for the change before the child node: keep the lane (a later edge descends)
                float needLc = (MathF.Abs(dz) / MathF.Tan(40.0f * DegToRad) + r * 0.8f + 4.0f) / rho;
                if (dz < 0f && uChange + needLc > plan.U[c] - 3.0f / rho)
                {
                    zLane = pv.Z;
                    plan.Z[c] = pv.Z;
                    needsTransition = MathF.Abs(MathF.Sqrt(pv.X * pv.X + pv.Y * pv.Y) - rho) > 0.15f;
                }
                if (needsTransition)
                {
                float rhoV = plan.Rho[v];
                float uDeadline = MathF.Min(plan.U[c] - 4.0f / rho, FirstFloorViolation(plan, side, rho, pv.Z, uChange, plan.U[c], EdgeOuter(plan, edgeId)));
                float avail = MathF.Max(1.0f, (uDeadline - uChange) * rho);
                float dLane = MathF.Sqrt(dz * dz + (rho - rhoV) * (rho - rhoV));
                float phiLc = SafeClamp(MathF.Atan2(dLane, MathF.Max(1.0f, avail - 2.0f * r * 0.25f)) * 1.15f, 14.0f * DegToRad, 42.0f * DegToRad);
                AppendLanePolygon(verts, side, rhoV, pv.Z, uCur, uChange, r, rMin);
                Vector3 cs = LanePoint(side, uChange, rhoV, pv.Z);
                verts.Add(new FVert(cs, r, rMin, false));
                bool ok = AppendTemplateTransition(plan, verts, cs, LaneTangent(side, uChange), side, rho, zLane, phiLc, r, rMin, 2.0f,
                    uChange + 0.5f * DegToRad, uChange + 75.0f * DegToRad, out uCur, firstCornerIsStart: true);
                if (!ok)
                    plan.AllEdgesFit = false;
                }
            }
            else if (needsTransition)
            {
                // the template angle must also finish the lane offset before the child node
                float availT = MathF.Max(2.0f, (plan.U[c] - uCur) * rho - 0.8f * r - 4.0f);
                float dLaneT = MathF.Sqrt(dz * dz + (rho - plan.Rho[v]) * (rho - plan.Rho[v]));
                float phiNeed = MathF.Min(45.0f * DegToRad, 1.2f * MathF.Atan2(dLaneT, availT));
                float phiUse = MathF.Max(MathF.Max(phiT, phiNeed), 6.0f * DegToRad);
                float rUse = MathF.Max(rMin, MathF.Min(r, (cover - 2.5f) / MathF.Max(phiUse, 1e-3f)));
                verts[0] = new FVert(pv, rUse, rMin, true);
                bool ok = AppendTemplateTransition(plan, verts, pv, tIn, side, rho, zLane, phiUse, rUse, rMin, cover,
                    uCur + 1.0f * DegToRad, uCur + 75.0f * DegToRad, out uCur);
                if (!ok)
                    plan.AllEdgesFit = false;
            }
            FinishEdgeOnLane(plan, edgeId, verts, side, rho, zLane, uCur, r, rMin);
        }

        /// <summary>Continues an internal edge on its lane from <paramref name="uLane"/> to the child bifurcation (placing it).</summary>
        private static void FinishEdgeOnLane(RoutePlan plan, int edgeId, List<FVert> verts, int side, float rho, float zLane, float uLane, float r, float rMin)
        {
            List<MutableNode> nodes = plan.Nodes;
            MutableEdge e = plan.Edges[edgeId];
            int c = e.ChildNodeId;
            float uMinNode = uLane + 3.0f / rho;
            float u = MathF.Max(plan.U[c], uMinNode);
            if (s_routerDebug != null && u > plan.U[c] + 1e-4f)
                s_routerDebug.AppendLine(System.FormattableString.Invariant($"  PUSH n{c} by {s_currentEdgeTag} front={plan.IsFront[e.ParentNodeId]}: {plan.U[c] * RadToDeg:F1} -> {u * RadToDeg:F1} (uLane={uLane * RadToDeg:F1})"));
            plan.U[c] = u;
            AppendLanePolygon(verts, side, rho, zLane, uLane, u, r, rMin);
            Vector3 pc = LanePoint(side, u, rho, zLane);
            verts.Add(new FVert(pc, r, rMin, true));
            nodes[c].Position = pc;
            Vector3 tc = LaneTangent(side, u);
            nodes[c].Tangent = tc;
            plan.TIn[c] = tc;
            plan.Placed[c] = true;
            e.Points = FilletToPoints(plan, verts);
            // exact G1 at the node: children start along the real final direction of the parent edge
            if (e.Points.Count >= 2)
            {
                Vector3 tReal = EstimateFinalEdgeDirection(e.Points);
                plan.TIn[c] = tReal;
                nodes[c].Tangent = tReal;
            }
        }

        /// <summary>
        /// Builds a leaf edge. Near leaf: S down onto its landing lane (ρ_pitch, z_Q) directly below the trunk, then the
        /// vertical landing corner. Far leaf: S up onto its pass lane over the near subtree, after the near subtree an S
        /// down onto the landing lane. Where the room is insufficient the leaf dives straight into the landing corner.
        /// </summary>
        private static void BuildLeaf(RoutePlan plan, int v, int leafEdge, bool isFar, Vector3 pv, Vector3 tIn, float rIn, int nearSubtreeNode)
        {
            if (s_routerDebug != null) s_currentEdgeTag = (isFar ? "farLeaf e" : "nearLeaf e") + leafEdge;
            List<MutableNode> nodes = plan.Nodes;
            MutableEdge e = plan.Edges[leafEdge];
            int k = e.ChildNodeId;
            Vector3 knee = nodes[k].Position;
            int side = plan.Side[k];
            float rho = plan.LaneRho;
            float r = plan.REdge[leafEdge], rMin = plan.RMinEdge[leafEdge];
            float zq = plan.ZQMin[k];
            plan.ZQ[k] = zq;
            float uK = plan.U[k];
            float rq = MathF.Max(plan.RLand, rMin);
            float landRoom = (rq + 2.5f) / rho;
            float cover = MathF.Max(2.0f * rIn, 6.0f) + CoverageMarginMm;
            float phi = isFar ? plan.PhiFar[v] : plan.PhiNear[v];
            float rUse = MathF.Max(rMin, MathF.Min(r, (cover - 2.5f) / MathF.Max(phi, 1e-3f)));
            float uV = plan.U[v];

            if (!isFar && plan.IsFront[v])
            {
                BuildFrontDiveLeaf(plan, v, leafEdge, pv, tIn, rIn);
                return;
            }

            var verts = new List<FVert> { new(pv, rUse, rMin, true) };
            bool passMode = plan.Z[k] > zq + 0.2f && plan.LeafPassEnd[k] > uV + 0.5f * DegToRad;
            if (!passMode)
            {
                // Direct dive when the node sits at (or closer than) the dive distance of the crotch-safe turn;
                // further upstream: S descent at that turn onto the landing lane, lane, landing corner.
                float phiS = MathF.Max(phi, MathF.Max(plan.PhiReq[v], 20.0f * DegToRad));
                float room = (uK - uV) * 0.5f * (rho + MathF.Sqrt(pv.X * pv.X + pv.Y * pv.Y));
                float hDive = DiveHorizontalMm(plan, v, leafEdge, phiS);
                float hLane = LeafLaneRoomMm(plan, v, leafEdge);
                s_lastLeafMode = System.FormattableString.Invariant($"room={room:F1} hDive={hDive:F1} hLane={hLane:F1} phiS={phiS * RadToDeg:F1}");
                if (room >= hLane - 1.0f)
                {
                    s_lastLeafMode += " S+lane";
                    bool ok = AppendTemplateTransition(plan, verts, pv, tIn, side, rho, zq, phiS, rUse, rMin, cover,
                        uV + 0.5f * DegToRad, uV + 70.0f * DegToRad, out float uL);
                    if (ok)
                    {
                        // the lane touch point may merge with the landing corner (never clip a fillet)
                        FVert last = verts[^1];
                        last.Keep = false;
                        verts[^1] = last;
                        if (uL < uK)
                            AppendLanePolygon(verts, side, rho, zq, uL, uK, r, rMin);
                        verts.Add(new FVert(new Vector3(knee.X, knee.Y, zq), rq, rMin, true));
                        verts.Add(new FVert(knee, rq, rq, true));
                        e.Points = FilletToPoints(plan, verts);
                        return;
                    }
                }
                BuildFrontDiveLeaf(plan, v, leafEdge, pv, tIn, rIn);
                return;
            }

            // Far leaf: pass lane over the near subtree first (on the parent's lane radius), landing on the pitch lane
            float rhoPass = plan.Rho[v];
            // never descend toward the diving near subtree: stay at least at node height until it has landed
            float zLane = MathF.Max(MathF.Max(plan.Z[k], zq), pv.Z);
            float uCur = uV;
            if (MathF.Abs(zLane - pv.Z) > 0.15f || MathF.Abs(MathF.Sqrt(pv.X * pv.X + pv.Y * pv.Y) - rhoPass) > 0.15f)
            {
                bool ok = AppendTemplateTransition(plan, verts, pv, tIn, side, rhoPass, zLane, MathF.Max(phi, 6.0f * DegToRad), rUse, rMin, cover,
                    uV + 1.0f * DegToRad, uV + 70.0f * DegToRad, out uCur);
                if (!ok)
                    plan.AllEdgesFit = false;
            }

            int nearParentEdge = plan.Nodes[nearSubtreeNode].ParentEdgeId;
            float nearR = nearParentEdge >= 0 ? plan.RPlan[nearParentEdge] : r;
            float uPass = MathF.Max(plan.LeafPassEnd[k], plan.USubMax[nearSubtreeNode] + (plan.RPlan[leafEdge] + nearR + plan.Gap + 2.0f) / rho);
            if (!isFar)
                uPass = plan.LeafPassEnd[k];
            float uDown = MathF.Max(uCur + 1.0f * DegToRad, uPass);
            float dzDown = zLane - zq;
            const float PhiDown = 30.0f * DegToRad;
            float sLen = dzDown > 0.2f ? (dzDown / MathF.Tan(PhiDown) + 2.0f * r * MathF.Tan(0.5f * PhiDown) + 2.0f) / rho : 0f;
            if (dzDown <= 0.2f)
            {
                AppendLanePolygon(verts, side, rhoPass, zLane, uCur, uK, r, rMin);
                verts.Add(new FVert(new Vector3(knee.X, knee.Y, zLane), rq, rMin, true));
                verts.Add(new FVert(knee, rq, rq, true));
                plan.ZQ[k] = zLane;
                e.Points = FilletToPoints(plan, verts);
                return;
            }
            if (uDown + sLen <= uK - landRoom)
            {
                AppendLanePolygon(verts, side, rhoPass, zLane, uCur, uDown, r, rMin);
                Vector3 dStart = LanePoint(side, uDown, rhoPass, zLane);
                verts.Add(new FVert(dStart, r, rMin, false));
                bool ok = AppendTemplateTransition(plan, verts, dStart, LaneTangent(side, uDown), side, rho, zq, PhiDown, r, rMin, 2.0f,
                    uDown + 0.5f * DegToRad, uK - 0.5f * landRoom, out float uL, firstCornerIsStart: true);
                if (!ok)
                    plan.AllEdgesFit = false;
                AppendLanePolygon(verts, side, rho, zq, uL, uK, r, rMin);
                verts.Add(new FVert(new Vector3(knee.X, knee.Y, zq), rq, rMin, true));
                verts.Add(new FVert(knee, rq, rq, true));
                e.Points = FilletToPoints(plan, verts);
                return;
            }

            // Not enough room for an S descent: dive from the pass lane at corner D straight into the landing corner Q.
            // The dive angle is the shallowest one (15..75 deg) whose two fillets and straight fit into the room after uPass.
            float rD = MathF.Max(rMin, MathF.Min(r, 1.6f * rMin));
            float availH = MathF.Max(0f, (uK - uDown) * 0.5f * (rho + rhoPass));
            float gamma = 75.0f * DegToRad;
            for (float gDeg = 15.0f; gDeg <= 75.0f; gDeg += 1.0f)
            {
                float g = gDeg * DegToRad;
                float need = rD * MathF.Tan(0.5f * g) + dzDown / MathF.Tan(g) + 0.5f;
                float tqD = rq * MathF.Tan(0.5f * (0.5f * MathF.PI - g));
                if (need <= availH && dzDown / MathF.Sin(g) >= rD * MathF.Tan(0.5f * g) + tqD + 0.6f)
                {
                    gamma = g;
                    break;
                }
            }
            float hNeed = rD * MathF.Tan(0.5f * gamma) + dzDown / MathF.Tan(gamma);
            float uD = MathF.Max(uCur + 0.5f * DegToRad, uK - hNeed / rhoPass);
            AppendLanePolygon(verts, side, rhoPass, zLane, uCur, uD, r, rMin);
            verts.Add(new FVert(LanePoint(side, uD, rhoPass, zLane), rD, rMin, true));
            verts.Add(new FVert(new Vector3(knee.X, knee.Y, zq), rq, rMin, true));
            verts.Add(new FVert(knee, rq, rq, true));
            e.Points = FilletToPoints(plan, verts);
        }

        /// <summary>
        /// Leaf diving directly from node <paramref name="v"/>: the dive height is chosen such that the opening with the
        /// already built far sibling lies in the target corridor and the leaf turn stays below the target limit.
        /// </summary>
        private static void BuildFrontDiveLeaf(RoutePlan plan, int v, int leafEdge, Vector3 pv, Vector3 tIn, float rIn)
        {
            VascularQualityLimits q = plan.Q;
            int farEdge = plan.FarEdge[v];
            MutableEdge far = plan.Edges[farEdge];
            float cover = MathF.Max(2.0f * rIn, 6.0f);
            Vector3 farDir = far.Points.Count >= 2 ? DirectionAtArc(far.Points, cover) : tIn;

            float phiTarget = plan.PhiNear[v];
            int k = plan.Edges[leafEdge].ChildNodeId;
            float zqMin = plan.ZQMin[k];
            float bestErr = float.MaxValue;
            float bestPhi = phiTarget;
            for (int it = 0; it < 13; it++)
            {
                float phiLo = plan.PhiReq.Length > v && plan.PhiReq[v] > 0f ? plan.PhiReq[v] : 8.0f * DegToRad;
                float phiHi = MathF.Max(phiLo, (q.TargetMaxJunctionTurnDeg - 3.0f) * DegToRad);
                float phi = SafeClamp(phiTarget + (it - 6) * 3.0f * DegToRad, phiLo, phiHi);
                bool fits = PlanDive(plan, leafEdge, pv, tIn, phi, zqMin, out Vector3 diveDir, out _, out _);
                float open = MathF.Acos(SafeClamp(Vector3.Dot(diveDir, farDir), -1f, 1f)) * RadToDeg;
                float turn = MathF.Acos(SafeClamp(Vector3.Dot(diveDir, tIn), -1f, 1f)) * RadToDeg;
                float err = MathF.Abs(phi - phiTarget) * RadToDeg * 0.1f + (fits ? 0f : 50.0f);
                if (open < q.TargetMinBifurcationDeg) err += 10.0f * (q.TargetMinBifurcationDeg - open);
                if (open > q.TargetMaxBifurcationDeg) err += 10.0f * (open - q.TargetMaxBifurcationDeg);
                if (turn > q.TargetMaxJunctionTurnDeg) err += 10.0f * (turn - q.TargetMaxJunctionTurnDeg);
                if (err < bestErr)
                {
                    bestErr = err;
                    bestPhi = phi;
                }
            }
            if (s_routerDebug != null)
                s_lastLeafMode += System.FormattableString.Invariant($" dive phi={bestPhi * RadToDeg:F1}");
            BuildLeafEdge(plan, leafEdge, pv, tIn, plan.REdge[leafEdge], bestPhi);
        }

        private static bool PlanDive(RoutePlan plan, int leafEdge, Vector3 pv, Vector3 tIn, float phi, float zqMin,
            out Vector3 diveDir, out float zq, out Vector3 c1)
        {
            MutableEdge e = plan.Edges[leafEdge];
            Vector3 knee = plan.Nodes[e.ChildNodeId].Position;
            float r = MathF.Max(plan.RMinEdge[leafEdge], plan.REdge[leafEdge]);
            float t1 = r * MathF.Tan(0.5f * phi);
            Vector3 c1Local = pv + t1 * tIn;
            c1 = c1Local;

            // bisection on zq: angle(tIn, Q - c1) increases as zq decreases (steeper dive)
            float zHi = c1.Z;
            float zLo = zqMin;
            float AngleFor(float zz)
            {
                Vector3 d = new Vector3(knee.X, knee.Y, zz) - c1Local;
                return MathF.Acos(SafeClamp(Vector3.Dot(tIn, Vector3.Normalize(d)), -1f, 1f));
            }

            zq = zLo;
            if (zHi <= zLo + 0.2f)
            {
                zq = zLo;
            }
            else
            {
                float aHi = AngleFor(zHi);
                float aLo = AngleFor(zLo);
                if (phi <= aHi) zq = zHi - 0.2f;
                else if (phi >= aLo) zq = zLo;
                else
                {
                    float l = zLo, h = zHi;
                    for (int it = 0; it < 24; it++)
                    {
                        float m = 0.5f * (l + h);
                        if (AngleFor(m) > phi) l = m;
                        else h = m;
                    }
                    zq = 0.5f * (l + h);
                }
            }
            Vector3 qPt = new(knee.X, knee.Y, zq);
            Vector3 dd = qPt - c1;
            float len = dd.Length();
            diveDir = len > 1e-4f ? dd / len : tIn;
            // landing fillet must fit above the knee and on the dive straight
            float gamma = MathF.Asin(SafeClamp(-diveDir.Z, -1f, 1f));
            float turnQ = 0.5f * MathF.PI - gamma;
            float tq = plan.RMinEdge[leafEdge] * MathF.Tan(0.5f * turnQ);
            bool fits = zq - StatorCoolingRingConstants.OutletKneeZMm >= tq + 0.3f && len >= t1 + tq + 1.0f;
            return fits;
        }

        private static void BuildLeafEdge(RoutePlan plan, int leafEdge, Vector3 pv, Vector3 tIn, float rNominal, float phi = float.NaN)
        {
            if (s_routerDebug != null) s_currentEdgeTag = "diveLeaf e" + leafEdge;
            MutableEdge e = plan.Edges[leafEdge];
            int k = e.ChildNodeId;
            Vector3 knee = plan.Nodes[k].Position;
            float rMin = plan.RMinEdge[leafEdge];
            float r = MathF.Max(rMin, rNominal);
            float zqMin = plan.ZQMin[k];
            if (float.IsNaN(phi))
                phi = plan.PhiNear.Length > 0 ? MathF.Max(20.0f * DegToRad, plan.ThetaEffRad * 0.7f) : 30.0f * DegToRad;

            bool fits = PlanDive(plan, leafEdge, pv, tIn, phi, zqMin, out _, out float zq, out Vector3 c1);
            if (!fits)
            {
                // try progressively steeper / shallower dives before giving up
                for (int it = 1; it <= 6 && !fits; it++)
                {
                    float alt = phi + ((it & 1) == 1 ? 1 : -1) * ((it + 1) / 2) * 5.0f * DegToRad;
                    alt = SafeClamp(alt, 6.0f * DegToRad, (plan.Q.TargetMaxJunctionTurnDeg - 2.0f) * DegToRad);
                    fits = PlanDive(plan, leafEdge, pv, tIn, alt, zqMin, out _, out zq, out c1);
                    if (fits) phi = alt;
                }
            }
            if (!fits)
                plan.AllEdgesFit = false;

            plan.ZQ[k] = zq;
            float rq = MathF.Max(plan.RLand, rMin);
            var verts = new List<FVert>
            {
                new(pv, r, rMin, true),
                new(c1, r, rMin, true)
            };
            // PathBalanceWeight (B5.4): one planned outward balance bow on short, inlet-near leaves
            float bow = PathBalanceBowMm(plan, k);
            Vector3 qBow = new(knee.X, knee.Y, zq);
            bow = MathF.Min(bow, 0.25f * Vector3.Distance(c1, qBow));
            if (bow > 0.3f)
            {
                Vector3 qPt = qBow;
                Vector3 mid = 0.5f * (c1 + qPt);
                float rm = MathF.Sqrt(mid.X * mid.X + mid.Y * mid.Y);
                Vector3 radial = rm > 1e-3f ? new Vector3(mid.X / rm, mid.Y / rm, 0f) : Vector3.UnitX;
                verts.Add(new FVert(mid + bow * radial, r, rMin, false));
            }
            verts.Add(new FVert(new Vector3(knee.X, knee.Y, zq), rq, rMin, true));
            verts.Add(new FVert(knee, rq, rq, true));
            e.Points = FilletToPoints(plan, verts);
        }

        /// <summary>
        /// Appends the template transition from <paramref name="start"/> (tangent <paramref name="tIn"/>) onto the lane
        /// (rho, z): corner C1 at <c>start + t1·tIn</c> turning by <paramref name="phi"/>, then the lane touch point E(u*).
        /// If the offset is too large for <paramref name="phi"/> within the window, a second steeper corner is inserted.
        /// </summary>
        private static bool AppendTemplateTransition(
            RoutePlan plan,
            List<FVert> verts,
            Vector3 start,
            Vector3 tIn,
            int side,
            float rho,
            float z,
            float phi,
            float r,
            float rMin,
            float cover,
            float uLo,
            float uHi,
            out float uLane,
            bool firstCornerIsStart = false,
            int depth = 0)
        {
            float t1 = r * MathF.Tan(0.5f * phi);
            Vector3 c1 = firstCornerIsStart ? start : start + t1 * tIn;

            float AngleAt(float u)
            {
                Vector3 d = LanePoint(side, u, rho, z) - c1;
                float l = d.Length();
                return l > 1e-5f ? MathF.Acos(SafeClamp(Vector3.Dot(tIn, d / l), -1f, 1f)) : MathF.PI;
            }

            // scan for the first u whose chord angle drops to phi (chord angle first decreases, later increases with ring curvature)
            const int Scan = 64;
            float uPrev = uLo;
            float aPrev = AngleAt(uLo);
            float uBest = uLo, aBest = aPrev;
            float uFound = float.NaN;
            if (aPrev <= phi)
            {
                uFound = uLo; // offset smaller than template allows: corner degenerates to small angle
            }
            else
            {
                for (int i = 1; i <= Scan; i++)
                {
                    float u = uLo + (uHi - uLo) * i / Scan;
                    float a = AngleAt(u);
                    if (a < aBest) { aBest = a; uBest = u; }
                    if (a <= phi)
                    {
                        float l = uPrev, h = u;
                        for (int it = 0; it < 22; it++)
                        {
                            float m = 0.5f * (l + h);
                            if (AngleAt(m) > phi) l = m;
                            else h = m;
                        }
                        uFound = 0.5f * (l + h);
                        break;
                    }
                    uPrev = u;
                    aPrev = a;
                }
            }

            bool ok = true;
            if (float.IsNaN(uFound) && depth >= 1)
            {
                // second stage could not reach the requested slope either: use the flattest reachable chord
                uFound = uBest;
                ok = false;
            }
            if (float.IsNaN(uFound))
            {
                // Offset too large for phi: two-stage S (C1 at phi, straight through the window, C2 steeper)
                Vector3 target = LanePoint(side, uBest, rho, z);
                Vector3 lateral = (target - c1) - Vector3.Dot(target - c1, tIn) * tIn;
                float latLen = lateral.Length();
                Vector3 nrm = latLen > 1e-5f ? lateral / latLen : Vector3.UnitZ;
                Vector3 dPhi = MathF.Cos(phi) * tIn + MathF.Sin(phi) * nrm;
                float l1 = t1 + cover + r * MathF.Tan(0.25f * MathF.PI * 0.5f);
                Vector3 c2 = c1 + l1 * dPhi;
                if (!firstCornerIsStart)
                    verts.Add(new FVert(c1, r, rMin, true));
                verts.Add(new FVert(c2, r, rMin, true));
                float phiS = MathF.Min(phi + 18.0f * DegToRad, 40.0f * DegToRad);
                ok = AppendTemplateTransition(plan, verts, c2, tIn, side, rho, z, phiS, r, rMin, 1.0f,
                    uLo, uHi + 30.0f * DegToRad, out uLane, firstCornerIsStart: true, depth: depth + 1);
                return ok;
            }

            // Never clip a fillet: advance the lane touch point until the straight between both fillets fits
            float needStraight = MathF.Max(0.8f, MathF.Min(cover, 3.0f));
            float StraightAt(float u)
            {
                Vector3 ee = LanePoint(side, u, rho, z);
                Vector3 dd = ee - c1;
                float len = dd.Length();
                if (len < 1e-4f) return -1f;
                Vector3 dn = dd / len;
                float a1 = MathF.Acos(SafeClamp(Vector3.Dot(tIn, dn), -1f, 1f));
                float a2 = MathF.Acos(SafeClamp(Vector3.Dot(dn, LaneTangent(side, u)), -1f, 1f));
                float tt1 = firstCornerIsStart ? r * MathF.Tan(0.5f * MathF.Min(a1, 3.0f)) : MathF.Min(t1, r * MathF.Tan(0.5f * MathF.Min(a1, 3.0f)));
                float tt2 = r * MathF.Tan(0.5f * MathF.Min(a2, 3.0f));
                return len - tt1 - tt2;
            }
            float uUse = uFound;
            for (int adv = 0; adv < 60 && StraightAt(uUse) < needStraight; adv++)
                uUse += 0.6f * DegToRad;
            if (StraightAt(uUse) < 0.3f)
                ok = false;

            if (!firstCornerIsStart)
                verts.Add(new FVert(c1, r, rMin, true));
            // the lane touch point may merge with the following lane vertices (never clip a fillet)
            verts.Add(new FVert(LanePoint(side, uUse, rho, z), r, rMin, false));
            uLane = uUse;
            return ok;
        }

        // =====================================================================
        // Lane primitives
        // =====================================================================

        private static float ThetaOf(int side, float u) => side > 0 ? MathF.PI - u : u - MathF.PI;

        private static Vector3 LanePoint(int side, float u, float rho, float z)
        {
            float th = ThetaOf(side, u);
            return new Vector3(rho * MathF.Cos(th), rho * MathF.Sin(th), z);
        }

        private static Vector3 LaneTangent(int side, float u)
        {
            float th = ThetaOf(side, u);
            return side > 0
                ? new Vector3(MathF.Sin(th), -MathF.Cos(th), 0f)
                : new Vector3(-MathF.Sin(th), MathF.Cos(th), 0f);
        }

        /// <summary>Appends the vertices of the tangent polygon of lane (rho, z) between u0 and u1 (exclusive end points).</summary>
        private static void AppendLanePolygon(List<FVert> verts, int side, float rho, float z, float u0, float u1, float r, float rMin)
        {
            float span = u1 - u0;
            if (span < 1e-4f)
                return;
            int n = Math.Max(1, (int)MathF.Ceiling(span / RingPolygonStepRad));
            float d = span / n;
            float rv = rho / MathF.Cos(0.5f * d);
            for (int j = 0; j < n; j++)
            {
                float u = u0 + (j + 0.5f) * d;
                verts.Add(new FVert(LanePoint(side, u, rv, z), r, rMin, false));
            }
        }

        // =====================================================================
        // Fillet engine (B5.2): exact circular corner rounding with corner merging
        // =====================================================================

        private static List<Vector3> FilletToPoints(RoutePlan plan, List<FVert> verts)
        {
            var output = new List<Vector3>(256);
            if (!FilletAndSample(verts, RouteSampleStepMm, output))
            {
                plan.AllEdgesFit = false;
                if (s_routerDebug != null)
                    s_routerDebug.AppendLine($"  CLIP in {s_currentEdgeTag}");
            }
            return output;
        }

        [ThreadStatic]
        private static string? s_currentEdgeTag;

        private static bool FilletAndSample(List<FVert> input, float ds, List<Vector3> output)
        {
            var v = new List<FVert>(input.Count);
            foreach (FVert fv in input)
            {
                if (v.Count > 0 && Vector3.DistanceSquared(v[^1].P, fv.P) < 1e-6f)
                {
                    FVert last = v[^1];
                    last.Keep |= fv.Keep;
                    v[^1] = last;
                    continue;
                }
                v.Add(fv);
            }
            if (v.Count < 2)
            {
                output.Add(input[0].P);
                if (input.Count > 1) output.Add(input[^1].P);
                return false;
            }

            bool ok = true;
            float[] phi = Array.Empty<float>();
            float[] t = Array.Empty<float>();
            float[] rr = Array.Empty<float>();
            for (int guard = 0; guard < 6 * v.Count + 16; guard++)
            {
                int n = v.Count;
                phi = new float[n];
                t = new float[n];
                rr = new float[n];
                for (int k = 1; k < n - 1; k++)
                {
                    Vector3 a = Vector3.Normalize(v[k].P - v[k - 1].P);
                    Vector3 b = Vector3.Normalize(v[k + 1].P - v[k].P);
                    float ang = MathF.Acos(SafeClamp(Vector3.Dot(a, b), -1f, 1f));
                    phi[k] = ang;
                    rr[k] = v[k].R;
                    t[k] = ang > 1e-4f ? v[k].R * MathF.Tan(0.5f * MathF.Min(ang, 3.05f)) : 0f;
                }

                int worst = -1;
                float worstRatio = 1.0f + 1e-4f;
                for (int k = 0; k < n - 1; k++)
                {
                    float len = Vector3.Distance(v[k].P, v[k + 1].P);
                    float need = t[k] + t[k + 1];
                    float ratio = need / MathF.Max(1e-6f, len);
                    if (ratio > worstRatio)
                    {
                        worstRatio = ratio;
                        worst = k;
                    }
                }
                if (worst < 0)
                    break;

                int i = worst, j = worst + 1;
                float segLen = Vector3.Distance(v[i].P, v[i + 1].P);
                // 1) shrink radii toward their minimum
                float ti = t[i], tj = t[j];
                float tiMin = i > 0 && i < n - 1 && phi[i] > 1e-4f ? v[i].RMin * MathF.Tan(0.5f * MathF.Min(phi[i], 3.05f)) : 0f;
                float tjMin = j > 0 && j < n - 1 && phi[j] > 1e-4f ? v[j].RMin * MathF.Tan(0.5f * MathF.Min(phi[j], 3.05f)) : 0f;
                if (tiMin + tjMin <= segLen && (ti > tiMin + 1e-5f || tj > tjMin + 1e-5f))
                {
                    float excess = ti + tj - segLen;
                    float slackI = ti - tiMin, slackJ = tj - tjMin;
                    float tot = slackI + slackJ;
                    float newTi = ti - excess * (slackI / tot);
                    float newTj = tj - excess * (slackJ / tot);
                    if (i > 0 && i < n - 1 && phi[i] > 1e-4f)
                    {
                        FVert fi = v[i];
                        fi.R = newTi / MathF.Tan(0.5f * MathF.Min(phi[i], 3.05f));
                        v[i] = fi;
                    }
                    if (j > 0 && j < n - 1 && phi[j] > 1e-4f)
                    {
                        FVert fj = v[j];
                        fj.R = newTj / MathF.Tan(0.5f * MathF.Min(phi[j], 3.05f));
                        v[j] = fj;
                    }
                    continue;
                }

                // 2) merge: remove the removable vertex with the smaller turn
                int removeIdx = -1;
                bool iRemovable = i > 0 && i < n - 1 && !v[i].Keep;
                bool jRemovable = j > 0 && j < n - 1 && !v[j].Keep;
                if (iRemovable && jRemovable) removeIdx = phi[i] <= phi[j] ? i : j;
                else if (iRemovable) removeIdx = i;
                else if (jRemovable) removeIdx = j;
                else
                {
                    // try removing a non-kept neighbour outside the segment
                    if (i - 1 > 0 && !v[i - 1].Keep) removeIdx = i - 1;
                    else if (j + 1 < n - 1 && !v[j + 1].Keep) removeIdx = j + 1;
                }

                if (removeIdx >= 0)
                {
                    v.RemoveAt(removeIdx);
                    continue;
                }

                // 3) both corners are fixed: clip below the minimum radius (flagged)
                ok = false;
                float s = segLen / MathF.Max(1e-6f, ti + tj);
                if (i > 0 && i < n - 1 && phi[i] > 1e-4f)
                {
                    FVert fi = v[i];
                    fi.R *= s * 0.999f;
                    fi.RMin = MathF.Min(fi.RMin, fi.R);
                    v[i] = fi;
                }
                if (j > 0 && j < n - 1 && phi[j] > 1e-4f)
                {
                    FVert fj = v[j];
                    fj.R *= s * 0.999f;
                    fj.RMin = MathF.Min(fj.RMin, fj.R);
                    v[j] = fj;
                }
            }

            // Sample
            int m = v.Count;
            output.Add(v[0].P);
            Vector3 cur = v[0].P;
            for (int k = 1; k < m - 1; k++)
            {
                Vector3 a = Vector3.Normalize(v[k].P - v[k - 1].P);
                Vector3 b = Vector3.Normalize(v[k + 1].P - v[k].P);
                float ang = MathF.Acos(SafeClamp(Vector3.Dot(a, b), -1f, 1f));
                if (ang < 1e-4f)
                {
                    AppendStraightSamples(output, cur, v[k].P, ds);
                    cur = v[k].P;
                    continue;
                }
                float rad = v[k].R;
                float tk = rad * MathF.Tan(0.5f * MathF.Min(ang, 3.05f));
                Vector3 t1 = v[k].P - tk * a;
                AppendStraightSamples(output, cur, t1, ds);
                Vector3 inward = b - Vector3.Dot(a, b) * a;
                float inLen = inward.Length();
                if (inLen < 1e-6f)
                {
                    cur = t1;
                    continue;
                }
                inward /= inLen;
                Vector3 center = t1 + rad * inward;
                int steps = Math.Max(2, (int)MathF.Ceiling(MathF.Max(rad * ang / ds, ang / (6.0f * DegToRad))));
                for (int s = 1; s <= steps; s++)
                {
                    float beta = ang * s / steps;
                    Vector3 pt = center - rad * MathF.Cos(beta) * inward + rad * MathF.Sin(beta) * a;
                    if (Vector3.DistanceSquared(pt, output[^1]) > 1e-8f)
                        output.Add(pt);
                }
                cur = output[^1];
            }
            AppendStraightSamples(output, cur, v[m - 1].P, ds);
            if (Vector3.DistanceSquared(output[^1], v[m - 1].P) > 1e-8f)
                output.Add(v[m - 1].P);
            else
                output[^1] = v[m - 1].P;
            return ok;
        }

        private static void AppendStraightSamples(List<Vector3> output, Vector3 from, Vector3 to, float ds)
        {
            float len = Vector3.Distance(from, to);
            if (len < 1e-5f)
                return;
            int steps = Math.Max(1, (int)MathF.Ceiling(len / ds));
            for (int s = 1; s <= steps; s++)
            {
                Vector3 pt = Vector3.Lerp(from, to, s / (float)steps);
                if (Vector3.DistanceSquared(pt, output[^1]) > 1e-8f)
                    output.Add(pt);
            }
        }

        private static List<Vector3> SampleStraight(Vector3 a, Vector3 b, float ds)
        {
            var list = new List<Vector3> { a };
            AppendStraightSamples(list, a, b, ds);
            if (list.Count < 2)
                list.Add(b);
            list[^1] = b;
            return list;
        }

        private static Vector3 DirectionAtArc(IReadOnlyList<Vector3> pts, float arc)
        {
            var arcs = new float[pts.Count];
            for (int k = 1; k < pts.Count; k++)
                arcs[k] = arcs[k - 1] + Vector3.Distance(pts[k], pts[k - 1]);
            return EstimateDirectionAtArcLength(pts, arcs, MathF.Min(arc, 0.45f * arcs[^1]));
        }

        /// <summary>
        /// Height of the planned balance bow of a leaf: PathBalanceWeight times the inlet proximity of its outlet
        /// (short paths near the inlet are lengthened, far paths untouched), smooth in both inputs.
        /// </summary>
        private static float PathBalanceBowMm(RoutePlan plan, int leafNode)
        {
            float beta = SafeClamp(plan.P.PathBalanceWeight, 0f, 1f);
            if (beta <= 1e-4f)
                return 0f;
            float u = plan.U[leafNode];
            float proximity = 1.0f - SmoothStep((u - 15.0f * DegToRad) / (120.0f * DegToRad));
            return 6.0f * beta * proximity;
        }

        /// <summary>Clamp that tolerates inverted bounds (returns their midpoint) — extreme designs must never throw.</summary>
        private static float SafeClamp(float x, float lo, float hi)
            => lo <= hi ? (x < lo ? lo : x > hi ? hi : x) : 0.5f * (lo + hi);

        /// <summary>Smooth saturation of <paramref name="x"/> into [lo, hi] (tanh-based, C∞, keeps GP responses continuous).</summary>
        private static float SoftClamp(float x, float lo, float hi)
        {
            float mid = 0.5f * (lo + hi);
            float half = 0.5f * (hi - lo);
            if (half <= 1e-6f)
                return mid;
            return mid + half * MathF.Tanh((x - mid) / half);
        }
    }
}
