using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using FluidForge.Core;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Thin domain adapter for <c>StatorCoolingRing</c> v5 delegating 3D vascular synthesis, spline
    /// optimization, quality evaluation, and 1D hydraulics directly to <c>FluidForge.Kernels.Vascular</c>.
    /// Zero v4 ring-lane heuristics, zero repair ladders, and zero homotopy toward Base (G6).
    /// </summary>
    public static class StatorCoolingRingVascularEngine
    {
        private const int PathCount = StatorCoolingRingConstants.OutletCount;
        private const float DegToRad = StatorCoolingRingConstants.DegToRad;
        private const float RadToDeg = StatorCoolingRingConstants.RadToDeg;

        /// <summary>Returns the 12 outlet angular positions in degrees: <c>theta_k = k * 30 + 15</c>.</summary>
        public static IReadOnlyList<float> GetOutletAnglesDeg()
        {
            var angles = new float[PathCount];
            for (int k = 0; k < PathCount; k++)
                angles[k] = k * 30.0f + 15.0f;
            return angles;
        }

        /// <summary>Returns the asymmetric HV 3-phase cable harness and NTC/resolver sensor keep-out capsules.</summary>
        public static ObstacleCapsule[] GetObstacleCapsules() => new[]
        {
            new ObstacleCapsule("HvPhaseRiser", new Vector3(0f, 43.0f, 0.0f), new Vector3(0f, 43.0f, 13.8f), 4.2f),
            new ObstacleCapsule("HvPhaseConduit", new Vector3(0f, 43.0f, 13.8f), new Vector3(0f, 102.0f, 13.8f), 4.2f),
            new ObstacleCapsule("SensorRiser", new Vector3(6.6f, 42.5f, 0.0f), new Vector3(6.6f, 42.5f, 13.8f), 2.4f),
            new ObstacleCapsule("SensorConduit", new Vector3(6.6f, 42.5f, 13.8f), new Vector3(6.6f, 102.0f, 13.8f), 2.4f)
        };

        /// <summary>Builds the 13 fixed boundary <see cref="VascularPort"/> descriptors (1 inlet + 12 outlets).</summary>
        public static IReadOnlyList<VascularPort> BuildVascularPorts(StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(targets);
            var ports = new List<VascularPort>(PathCount + 1)
            {
                new("inlet",
                    new Vector3(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, StatorCoolingRingConstants.DefaultInletZMm),
                    Vector3.UnitX, targets.InletRadiusMm, PathCount)
            };
            IReadOnlyList<float> anglesDeg = GetOutletAnglesDeg();
            for (int k = 0; k < PathCount; k++)
            {
                float rad = anglesDeg[k] * DegToRad;
                ports.Add(new VascularPort(
                    $"outlet_{k + 1:D2}",
                    new Vector3(targets.PitchCircleRadiusMm * MathF.Cos(rad), targets.PitchCircleRadiusMm * MathF.Sin(rad), StatorCoolingRingConstants.OutletKneeZMm),
                    Vector3.UnitZ, targets.OutletRadiusMm, 1.0f));
            }
            return ports;
        }

        /// <summary>Samples a cubic Hermite spline between <paramref name="p0"/> and <paramref name="p1"/>.</summary>
        public static List<Vector3> SampleCubicHermite(Vector3 p0, Vector3 p1, Vector3 t0, Vector3 t1, int samples)
        {
            int count = Math.Max(2, samples);
            var result = new List<Vector3>(count);
            for (int i = 0; i < count; i++)
            {
                float u = i / (float)(count - 1), u2 = u * u, u3 = u2 * u;
                Vector3 pt = (2f * u3 - 3f * u2 + 1f) * p0 + (u3 - 2f * u2 + u) * t0 + (-2f * u3 + 3f * u2) * p1 + (u3 - u2) * t1;
                if (result.Count == 0 || (pt - result[^1]).LengthSquared() > 1e-8f)
                    result.Add(pt);
            }
            if (result.Count == 1) result.Add(p1); else result[^1] = p1;
            return result;
        }

        /// <summary>Evaluates the locally scaled structural wall thickness for a channel of fluid radius <paramref name="fluidRadiusMm"/>.</summary>
        public static float EvaluateLocalWallThicknessMm(float fluidRadiusMm, StatorCoolingRingTargets targets, bool isInletNeck = false)
        {
            if (isInletNeck) return MathF.Max(4.2f, targets.WallThicknessMm + 1.5f);
            return Math.Clamp(targets.WallThicknessMm + 0.30f * MathF.Max(0f, fluidRadiusMm - targets.OutletRadiusMm), targets.WallThicknessMm, 4.2f);
        }

        /// <summary>Evaluates directional cross-section fluid radius via <see cref="KV.CrossSectionSpec"/>.</summary>
        public static float EvaluateTeardropCrossSectionRadius(
            float fluidRadiusMm, float aspect, Vector3 dirWorld, Vector3 localZ,
            float endCircularFade = 1.0f, CrossSectionProfile profile = CrossSectionProfile.SmoothTeardrop45, Vector3? buildDirection = null)
        {
            KV.CrossSectionSpec spec = KV.CrossSectionSpec.Create(MapProfile(profile), buildDirection ?? Vector3.UnitZ, aspect);
            return spec.Radius(fluidRadiusMm, dirWorld, localZ, endCircularFade);
        }

        /// <summary>No-op debug hook retained for probe compatibility.</summary>
        public static void SetRouterDebug(bool enabled) { }

        /// <summary>No-op debug hook retained for probe compatibility.</summary>
        public static string GetRouterDebug() => string.Empty;

        /// <summary>
        /// Builds the domain-agnostic <see cref="KV.VascularProblemSpec"/> for <c>StatorCoolingRing</c>
        /// from <paramref name="p"/> and <paramref name="targets"/>.
        /// </summary>
        public static KV.VascularProblemSpec BuildProblemSpec(StatorCoolingRingParams p, StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(targets);
            float inletZ = StatorCoolingRingConstants.DefaultInletZMm;
            float outletKneeZ = StatorCoolingRingConstants.OutletKneeZMm;

            var inlets = new[]
            {
                new KV.VascularPort("inlet", new Vector3(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, inletZ),
                    Vector3.UnitX, targets.InletRadiusMm, FlowWeight: PathCount, StraightLeadInMm: 3.5f)
            };

            IReadOnlyList<float> anglesDeg = GetOutletAnglesDeg();
            var outlets = new List<KV.VascularPort>(PathCount);
            var outletXY = new Vector2[PathCount];
            for (int k = 0; k < PathCount; k++)
            {
                float rad = anglesDeg[k] * DegToRad;
                float ox = targets.PitchCircleRadiusMm * MathF.Cos(rad), oy = targets.PitchCircleRadiusMm * MathF.Sin(rad);
                outletXY[k] = new Vector2(ox, oy);
                outlets.Add(new KV.VascularPort($"outlet_{k + 1:D2}", new Vector3(ox, oy, outletKneeZ), Vector3.UnitZ, targets.OutletRadiusMm, 1.0f, 7.0f));
            }

            var keepIn = new KV.AnnularRingKeepIn(
                minInnerRadiusMm: targets.MinInnerRadiusMm,
                maxOuterRadiusMm: targets.MaxOuterRadiusMm,
                minAxialMm: StatorCoolingRingConstants.DefaultFlangeHeightMm,
                maxAxialMm: targets.MaxTotalHeightMm,
                outerRadiusExempt: pos =>
                {
                    float dz = pos.Z - inletZ;
                    return pos.X < StatorCoolingRingConstants.InletCorridorCutoffXMm && (pos.Y * pos.Y + dz * dz) <= 100.0f;
                },
                minAxialExempt: pos =>
                {
                    if (pos.Z > 15.0f) return false;
                    for (int i = 0; i < outletXY.Length; i++)
                    {
                        float dx = pos.X - outletXY[i].X, dy = pos.Y - outletXY[i].Y;
                        if (dx * dx + dy * dy <= 7.5f * 7.5f) return true;
                    }
                    return false;
                },
                exemptMinAxialMm: outletKneeZ - 0.5f);

            var obstacles = new List<KV.VascularObstacleSpec>(9);
            for (int i = 0; i < StatorCoolingRingConstants.BoltAnglesDeg.Length; i++)
            {
                float rad = StatorCoolingRingConstants.BoltAnglesDeg[i] * DegToRad;
                float bx = targets.BoltCircleRadiusMm * MathF.Cos(rad), by = targets.BoltCircleRadiusMm * MathF.Sin(rad);
                obstacles.Add(new KV.VascularObstacleSpec(
                    $"M5Bolt_{i + 1}",
                    new KV.CylinderObstacleSdf(new Vector3(bx, by, 0f), new Vector3(bx, by, targets.MaxTotalHeightMm), targets.BoltKeepOutRadiusMm),
                    targets.MinRequiredBoltClearanceMm));
            }
            foreach (ObstacleCapsule cap in GetObstacleCapsules())
                obstacles.Add(new KV.VascularObstacleSpec(cap.Name, new KV.CapsuleObstacleSdf(cap.Start, cap.End, cap.RadiusMm), targets.MinRequiredObstacleClearanceMm));

            obstacles.Add(new KV.VascularObstacleSpec(
                "SW24HexPlane",
                new KV.HalfSpaceObstacleSdf(
                    new Vector3(StatorCoolingRingConstants.HexBackXMm, 0f, 0f),
                    Vector3.UnitX,
                    exemptRegion: pos =>
                    {
                        float dz = pos.Z - inletZ;
                        return pos.X < StatorCoolingRingConstants.InletCorridorCutoffXMm &&
                               pos.X >= StatorCoolingRingConstants.HexBackXMm - 0.5f &&
                               (pos.Y * pos.Y + dz * dz) <= 16.0f;
                    }),
                2.0f));

            const float splitBarrierHalfWidthMm = 6.5f;
            float splitRad = ResolveSplitRayAngleDeg(75.0f * Math.Clamp(p.UpperLowerSplitBias, -1f, 1f), anglesDeg, targets.PitchCircleRadiusMm, splitBarrierHalfWidthMm) * DegToRad;
            Vector3 rayDir = new(MathF.Cos(splitRad), MathF.Sin(splitRad), 0f);
            Vector3 planeNormal = new(-MathF.Sin(splitRad), MathF.Cos(splitRad), 0f);
            var costModifiers = new KV.ISdfCostModifier[]
            {
                new KV.SoftBarrierPlaneCostModifier(
                    planePoint: Vector3.Zero,
                    planeNormal: planeNormal,
                    halfWidthMm: splitBarrierHalfWidthMm,
                    penaltyWeight: 7.0f,
                    activeRegion: pos => Vector3.Dot(new Vector3(pos.X, pos.Y, 0f), rayDir) > 0f)
            };

            KV.CrossSectionSpec section = KV.CrossSectionSpec.Create(MapProfile(targets.CrossSectionProfile), targets.BuildDirectionUnit, p.CrossSectionAspect);
            KV.VascularHardLimits limits = KV.VascularHardLimits.Default with
            {
                MinChannelRadiusMm = targets.MinBranchRadiusMm,
                MaxFluidVolumeMm3 = targets.MaxFluidVolumeMm3,
                MinFluidVolumeMm3 = StatorCoolingRingGeometryConstraints.DefaultMinFluidVolumeMm3
            };

            return new KV.VascularProblemSpec(
                Name: "StatorCoolingRing",
                Inlets: inlets,
                Outlets: outlets,
                KeepIn: keepIn,
                Obstacles: obstacles,
                CostModifiers: costModifiers,
                CrossSection: section,
                WallThicknessEvaluator: r => EvaluateLocalWallThicknessMm(r, targets),
                Limits: limits,
                RoutingUpAxis: targets.BuildDirectionUnit);
        }

        /// <summary>
        /// Angle of the soft split barrier ray for <c>UpperLowerSplitBias</c>. The barrier is a ridge in the geodesic cost field;
        /// when the ridge lies on top of an outlet that outlet has to be reached through the ridge and the tree degenerates
        /// (measured: +30...+75 % pressure drop and Cv +0.4 inside a window of about 6 degrees around every outlet, 20 % of the
        /// parameter range, i.e. a "spike" response a Bayesian optimizer would waste CFD runs on). The ray therefore never rests
        /// inside the barrier half-width (+1.5 mm) of an outlet: while the requested angle is inside such a window the ray
        /// stays at its edge on the requested side and jumps over the outlet when the request crosses it. Between outlets the
        /// mapping is the identity, so the response is a clean staircase of outlet partitions instead of staircase plus spikes.
        /// </summary>
        internal static float ResolveSplitRayAngleDeg(float requestedDeg, IReadOnlyList<float> outletAnglesDeg, float pitchRadiusMm, float barrierHalfWidthMm)
        {
            float w = MathF.Asin(Math.Clamp((barrierHalfWidthMm + 1.5f) / MathF.Max(pitchRadiusMm, 1.0f), 0.0f, 0.99f)) / DegToRad;
            float u = requestedDeg;
            for (int pass = 0; pass < 4; pass++)
            {
                bool moved = false;
                foreach (float phi in outletAnglesDeg)
                {
                    float d = ((u - phi + 540.0f) % 360.0f + 360.0f) % 360.0f - 180.0f;
                    if (MathF.Abs(d) >= w) continue;
                    u = phi + (d >= 0.0f ? w : -w);
                    moved = true;
                }
                if (!moved) break;
            }
            return u;
        }

        /// <summary>Maps project design parameters to domain-agnostic <see cref="KV.VascularSynthesisOptions"/>.</summary>
        public static KV.VascularSynthesisOptions ToSynthesisOptions(StatorCoolingRingParams p) => new(
            BranchingAlpha: p.BranchingAlpha,
            TargetBranchAngleDeg: p.TargetBranchAngleDeg,
            MinBendRadiusRatio: p.MinBendRadiusRatio,
            PathBalanceWeight: p.PathBalanceWeight,
            MurrayExponent: p.MurrayExponent,
            BaseChannelScale: p.BaseChannelScale,
            ObstacleOverpassBias: p.ObstacleOverpassBias,
            HydraulicBalanceGain: p.HydraulicBalanceGain,
            ResidualThroatTilt: p.ResidualThroatTilt);

        /// <summary>Synthesizes the complete 12-path vascular network via <see cref="KV.VascularEngine.Build"/>.</summary>
        public static VascularNetwork BuildVascularNetwork(StatorCoolingRingParams p, StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(targets);
            KV.VascularProblemSpec spec = BuildProblemSpec(p, targets);
            KV.VascularSynthesisOptions opts = ToSynthesisOptions(p) with { AdditivePreBalancing = targets.AdditivePreBalancing };
            KV.VascularNetwork kNet = KV.VascularEngine.Build(spec, opts);
            return ConvertKernelNetwork(kNet, spec, p, targets);
        }

        /// <summary>
        /// Builds and evaluates the vascular network honestly without any repair ladder or homotopy toward Base (G6).
        /// </summary>
        public static VascularBuildResult BuildValidatedNetwork(
            StatorCoolingRingParams p, StatorCoolingRingTargets targets, StatorCoolingRingParams? homotopyBase = null)
        {
            VascularNetwork net = BuildVascularNetwork(p, targets);
            StatorCoolingRingPackagingReport rep = EvaluateAnalyticalPackaging(net, p, targets);
            VascularGateResult[] gates = VascularGateEvaluator.Evaluate(rep, targets);
            VascularGateResult? worst = VascularGateEvaluator.Worst(gates);
            string worstGate = worst?.Name ?? "";
            float worstMargin = worst?.NormalizedMargin ?? 1f;
            string reason = rep.IsFeasible ? VascularReasonCodes.Ok : VascularReasonCodes.FromGate(worstGate);
            return new VascularBuildResult(net, rep, RepairStage: 0, reason, rep.IsFeasible ? "" : worstGate, worstMargin, HomotopyT: 1.0f, EffectiveParameters: null, RawReasonCode: reason);
        }

        /// <summary>Evaluates analytical packaging and all 9 hard v5 gates directly from parameters.</summary>
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            IReadOnlyDictionary<string, float> parameters, ProjectConfig? project = null)
        {
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            StatorCoolingRingParams p = StatorCoolingRingParams.Read(parameters);
            VascularNetwork net = BuildVascularNetwork(p, targets);
            return EvaluateAnalyticalPackaging(net, p, targets);
        }

        /// <summary>Evaluates analytical packaging and all 9 hard v5 gates on a prebuilt <see cref="VascularNetwork"/>.</summary>
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            VascularNetwork network, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(network);
            ArgumentNullException.ThrowIfNull(targets);

            KV.VascularProblemSpec spec = network.KernelProblem ?? BuildProblemSpec(p, targets);
            KV.VascularTopologyGraph graph = network.KernelGraph!;
            KV.VascularQualityReport q = network.KernelQuality ?? KV.VascularQualityEvaluator.Evaluate(graph, spec);

            // Compute domain packaging diagnostics (inner/outer R, max Z, bolt/HV clearance) from the exact swept curve
            float minInnerR = float.PositiveInfinity, maxOuterR = 0f, maxZ = 0f;
            float minBoltClr = float.PositiveInfinity, minObsClr = float.PositiveInfinity;
            KV.CrossSectionSpec sec = spec.CrossSection;
            int boltCount = StatorCoolingRingConstants.BoltAnglesDeg.Length;

            foreach (KV.VascularGraphEdge edge in graph.Edges)
            {
                int n = edge.Points.Count;
                for (int k = 0; k < n; k++)
                {
                    Vector3 pt = edge.Points[k];
                    float rFl = edge.RadiiMm[k], fade = edge.EndCircularFades[k], wall = spec.EvaluateWallThickness(rFl);
                    Vector3 tan = k == 0 ? (n > 1 ? SafeNorm(edge.Points[1] - pt, Vector3.UnitX) : Vector3.UnitX)
                        : k == n - 1 ? SafeNorm(pt - edge.Points[n - 2], Vector3.UnitZ)
                        : SafeNorm(edge.Points[k + 1] - edge.Points[k - 1], Vector3.UnitX);

                    float rXY = MathF.Sqrt(pt.X * pt.X + pt.Y * pt.Y);
                    Vector3 radXY = rXY > 1e-5f ? new Vector3(pt.X / rXY, pt.Y / rXY, 0f) : Vector3.UnitX;
                    minInnerR = MathF.Min(minInnerR, rXY - (sec.Radius(rFl, -radXY, tan, fade) + wall));
                    bool inInletCorridor = pt.X < StatorCoolingRingConstants.InletCorridorCutoffXMm &&
                        (pt.Y * pt.Y + (pt.Z - StatorCoolingRingConstants.DefaultInletZMm) * (pt.Z - StatorCoolingRingConstants.DefaultInletZMm)) <= 100.0f;
                    if (!inInletCorridor)
                        maxOuterR = MathF.Max(maxOuterR, rXY + sec.Radius(rFl, radXY, tan, fade) + wall);
                    maxZ = MathF.Max(maxZ, pt.Z + sec.Radius(rFl, Vector3.UnitZ, tan, fade) + wall);

                    for (int o = 0; o < spec.Obstacles.Count; o++)
                    {
                        KV.VascularObstacleSpec obs = spec.Obstacles[o];
                        float d = obs.Sdf.EvaluateDistanceAndGradient(pt, out Vector3 g);
                        float clr = d - (sec.Radius(rFl, -g, tan, fade) + wall);
                        if (o < boltCount) minBoltClr = MathF.Min(minBoltClr, clr);
                        else if (o < boltCount + 4) minObsClr = MathF.Min(minObsClr, clr);
                    }
                }
            }

            return new StatorCoolingRingPackagingReport(
                InnerRadiusMm: float.IsFinite(minInnerR) ? minInnerR : targets.MinInnerRadiusMm,
                OuterRadiusMm: maxOuterR,
                TotalHeightMm: maxZ,
                MinBoltClearanceMm: float.IsFinite(minBoltClr) ? minBoltClr : 100f,
                MinObstacleClearanceMm: float.IsFinite(minObsClr) ? minObsClr : 100f,
                MinBranchRadiusMm: q.MinBranchRadiusMm,
                MinUnbundledGapMm: q.MinUnbundledGapMm,
                SliverGapCount: q.SliverGapCount,
                IsFeasible: q.IsFeasible,
                SelfIntersectionCount: q.SelfIntersectionCount,
                UnintendedCrossOrMergeCount: q.UnintendedCrossOrMergeCount,
                MinBendRadiusRatio: q.MinBendRadiusRatio,
                MinBifurcationAngleDeg: q.MinBifurcationAngleDeg,
                MaxBifurcationAngleDeg: q.MaxBifurcationAngleDeg,
                MaxJunctionTurnAngleDeg: q.MaxJunctionTurnAngleDeg,
                MaxTaperSlope: q.MaxTaperSlope,
                MaxNormalizedTortuosity: q.NormalizedTortuosity,
                MaxExcessTurnAngleDeg: q.MaxExcessTurnAngleDeg,
                Locations: default,
                MinKeepInClearanceMm: q.MinKeepInClearanceMm,
                EstimatedFluidVolumeMm3: q.EstimatedFluidVolumeMm3,
                PredictedPressureDropPa: network.PredictedPressureDropPa,
                PredictedFlowImbalanceCv: network.PredictedFlowImbalanceCv,
                KernelQuality: q);
        }

        /// <summary>Returns inter-tube rib segments (disabled by default in <see cref="StatorCoolingRingTargets"/>).</summary>
        public static IReadOnlyList<RibSegment> BuildInterTubeRibSegments(VascularNetwork network, StatorCoolingRingTargets targets)
            => Array.Empty<RibSegment>();

        /// <summary>Returns adaptive support rib curves (unused in v5; retained for compatibility).</summary>
        public static IReadOnlyList<RibSegment> BuildAdaptiveSupportRibCurves(VascularNetwork network, StatorCoolingRingTargets targets)
            => Array.Empty<RibSegment>();

        private static VascularNetwork ConvertKernelNetwork(
            KV.VascularNetwork kNet, KV.VascularProblemSpec spec, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
        {
            KV.VascularTopologyGraph g = kNet.Graph;
            var parentEdgeByNode = new int[g.Nodes.Count];
            Array.Fill(parentEdgeByNode, -1);
            var childEdgesByNode = new List<int>[g.Nodes.Count];
            for (int i = 0; i < g.Nodes.Count; i++) childEdgesByNode[i] = new List<int>(2);
            foreach (KV.VascularGraphEdge e in g.Edges)
            {
                if (e.EndNodeId >= 0 && e.EndNodeId < parentEdgeByNode.Length) parentEdgeByNode[e.EndNodeId] = e.Id;
                if (e.StartNodeId >= 0 && e.StartNodeId < childEdgesByNode.Length) childEdgesByNode[e.StartNodeId].Add(e.Id);
            }

            var treeNodes = new VascularTreeNode[g.Nodes.Count];
            for (int i = 0; i < g.Nodes.Count; i++)
            {
                KV.VascularGraphNode n = g.Nodes[i];
                VascularTreeNodeKind kind = n.Kind switch
                {
                    KV.VascularNodeKind.Inlet => VascularTreeNodeKind.InletRoot,
                    KV.VascularNodeKind.Outlet => VascularTreeNodeKind.OutletTerminal,
                    _ => VascularTreeNodeKind.Bifurcation
                };
                treeNodes[i] = new VascularTreeNode(n.Id, kind, n.Position, n.Tangent, parentEdgeByNode[i], childEdgesByNode[i], n.Kind == KV.VascularNodeKind.Outlet ? n.PortIndex : -1);
            }

            var treeEdges = new VascularTreeEdge[g.Edges.Count];
            for (int i = 0; i < g.Edges.Count; i++)
            {
                KV.VascularGraphEdge e = g.Edges[i];
                float nomR = 0.5f * (e.StartRadiusMm + e.EndRadiusMm);
                treeEdges[i] = new VascularTreeEdge(e.Id, e.StartNodeId, e.EndNodeId, e.FlowWeight, nomR, e.Points, e.RadiiMm, e.EndCircularFades);
            }
            var tree = new VascularTree(treeNodes, treeEdges);

            // Reconstruct root-to-outlet paths and Upper/Lower counts from the two subtrees of the root split
            IReadOnlyList<float> anglesDeg = GetOutletAnglesDeg();
            var paths = new VascularPath[PathCount];
            var branchEdgeIdByOutlet = new int[PathCount];
            var ySumByBranch = new Dictionary<int, (float SumY, int Count)>();
            var chains = new List<VascularTreeEdge>[PathCount];
            var terms = new VascularTreeNode[PathCount];
            for (int k = 0; k < PathCount; k++)
            {
                VascularTreeNode term = treeNodes.First(n => n.Kind == VascularTreeNodeKind.OutletTerminal && n.OutletIndex == k);
                terms[k] = term;
                var chain = new List<VascularTreeEdge>();
                int cur = term.Id;
                while (cur >= 0 && treeNodes[cur].ParentEdgeId >= 0 && chain.Count <= g.Edges.Count)
                {
                    VascularTreeEdge pe = treeEdges[treeNodes[cur].ParentEdgeId];
                    chain.Add(pe);
                    cur = pe.ParentNodeId;
                }
                chain.Reverse();
                chains[k] = chain;
                int bId = chain.Count > 1 ? chain[1].Id : (chain.Count > 0 ? chain[0].Id : -1);
                branchEdgeIdByOutlet[k] = bId;
                ySumByBranch[bId] = ySumByBranch.TryGetValue(bId, out var acc) ? (acc.SumY + term.Position.Y, acc.Count + 1) : (term.Position.Y, 1);
            }
            int upperBranchId = ySumByBranch.Count >= 2
                ? ySumByBranch.OrderByDescending(kv => kv.Value.SumY / kv.Value.Count).First().Key
                : -999;

            int upperCount = 0, lowerCount = 0;
            for (int k = 0; k < PathCount; k++)
            {
                VascularTreeNode term = terms[k];
                List<VascularTreeEdge> chain = chains[k];
                var pts = new List<Vector3>(64);
                var rads = new List<float>(64);
                var mults = new List<float>(64);
                float len = 0f, resIdx = 0f;
                foreach (VascularTreeEdge ce in chain)
                {
                    int start = pts.Count > 0 ? 1 : 0;
                    for (int s = start; s < ce.Points.Count; s++)
                    {
                        if (pts.Count > 0)
                        {
                            float ds = Vector3.Distance(pts[^1], ce.Points[s]);
                            len += ds;
                            float r = MathF.Max(0.5f, ce.Radii[s]);
                            resIdx += ds / (r * r * r * r);
                        }
                        pts.Add(ce.Points[s]);
                        rads.Add(ce.Radii[s]);
                        mults.Add(ce.FlowWeight);
                    }
                }

                bool isUpper = upperBranchId != -999 ? branchEdgeIdByOutlet[k] == upperBranchId : term.Position.Y >= 0f;
                if (isUpper) upperCount++; else lowerCount++;

                float balFactor = term.ParentEdgeId >= 0 && targets.OutletRadiusMm > 1e-4f
                    ? treeEdges[term.ParentEdgeId].Radii[^1] / targets.OutletRadiusMm
                    : 1.0f;

                paths[k] = new VascularPath(k, anglesDeg[k], isUpper, pts, rads, mults, len, resIdx, balFactor);
            }

            return new VascularNetwork(
                tree, paths, upperCount, lowerCount, 75.0f * Math.Clamp(p.UpperLowerSplitBias, -1f, 1f),
                UpperBoundaryPathIndex: 0, LowerBoundaryPathIndex: PathCount - 1,
                MeanPairwiseCenterlineSpreadMm: kNet.Quality.MeanPairwiseSpreadMm,
                KernelGraph: g, KernelProblem: spec, KernelQuality: kNet.Quality,
                PredictedPressureDropPa: kNet.PredictedPressureDropPa,
                PredictedFlowImbalanceCv: kNet.PredictedFlowImbalanceCv,
                ChannelReynolds: kNet.ChannelReynolds);
        }

        private static KV.CrossSectionProfile MapProfile(CrossSectionProfile p) => p switch
        {
            CrossSectionProfile.SmoothTeardrop45 => KV.CrossSectionProfile.SmoothTeardrop45,
            CrossSectionProfile.Elliptical => KV.CrossSectionProfile.Elliptical,
            _ => KV.CrossSectionProfile.Circular
        };

        private static Vector3 SafeNorm(Vector3 v, Vector3 fb)
        {
            float lsq = v.LengthSquared();
            return lsq > 1e-10f ? v / MathF.Sqrt(lsq) : fb;
        }
    }
}
