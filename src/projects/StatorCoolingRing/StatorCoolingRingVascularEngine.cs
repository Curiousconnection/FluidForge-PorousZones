using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Pure-C# v4 geodesic BOT/GCO vascular tree engine for <c>StatorCoolingRing</c>.
    /// Implements:
    /// Phase 1: 2.8 mm multi-radius 3D clearance grid &amp; watershed-aware geodesics with dynamic Z_land;
    /// Phase 2: Deterministic planar binary BOT tree, Weiszfeld junction optimization &amp; PathBalanceWeight guard;
    /// Phase 3: Continuous 3D PBD edge relaxation (bow, tension, G1 Y-angle, curvature, arc-filtered distance, teardrop SDF)
    ///          plus a final 20-iteration Gauss-Seidel clamp without resampling;
    /// Phase 4: Tree 1D Blasius + Idelchik bend/Y hydraulics &amp; terminal pre-balancing;
    /// Diagnostics &amp; tree-based inter-tube/support rib synthesis — with zero PicoGK dependency.
    /// </summary>
    public static class StatorCoolingRingVascularEngine
    {
        private const int PathCount = StatorCoolingRingConstants.OutletCount;
        private const float DegToRad = StatorCoolingRingConstants.DegToRad;
        private const float RadToDeg = StatorCoolingRingConstants.RadToDeg;

        // 2.8 mm Clearance Grid bounds: X,Y in [-96, 96], Z in [6, 54]
        private const float GridOriginXY = -96.0f;
        private const float GridOriginZ = 6.0f;
        private const float GridSpacing = 2.8f;
        private const int GridNx = 70;
        private const int GridNy = 70;
        private const int GridNz = 19;
        private const int GridTotalCells = GridNx * GridNy * GridNz;

        // Phase 3 PBD parameters
        private const int PbdActiveIterations = 48;
        private const int PbdGaussSeidelIterations = 18;
        private const int PbdTotalIterations = PbdActiveIterations + PbdGaussSeidelIterations;
        private const int PbdResampleInterval = 12;

        // Physical water properties at 20 C (matching openfoam.json) for 1D tree hydraulics
        private const float WaterDensityKgM3 = 998.2f;
        private const float WaterViscosityPaS = 0.001002f;
        private const float TotalVolumetricFlowM3S = 0.00016667f;

        private sealed class MutableEdge
        {
            public int Id;
            public int ParentNodeId;
            public int ChildNodeId;
            public float FlowWeight;
            public float MurrayRadiusMm;
            public float RequiredWallMm;
            public float MinBendRadiusMm;
            public bool IsBridgeEdge;
            public List<Vector3> Points = new();
            public List<float> Radii = new();
            public List<float> EndCircularFades = new();
        }

        private sealed class MutableNode
        {
            public int Id;
            public VascularTreeNodeKind Kind;
            public Vector3 Position;
            public Vector3 Tangent;
            public int ParentEdgeId = -1;
            public readonly List<int> ChildEdgeIds = new();
            public int OutletIndex = -1;
            public float SubtreeFlow;
            public float UnwrappedAngleRad;
            public bool IsUpper;
        }

        private readonly record struct StatorSdfContext(
            StatorRadialKeepInSdf RadialKeepIn,
            StatorAxialKeepInSdf AxialKeepIn,
            StatorRingKeepInSdf RingKeepIn,
            VerticalCylinderObstacleSdf[] BoltObstacles,
            CapsuleObstacleSdf[] CapsuleObstacles,
            Sw24HexPlaneObstacleSdf Sw24Obstacle,
            ObstacleCapsule[] RawCapsules,
            Vector2[] OutletXY,
            float[] OutletAnglesDeg,
            float ZLandMm,
            float RLandMm);

        private sealed class ClusterItem
        {
            public int NodeId;
            public float FlowWeight;
            public float UnwrappedAngleRad;
            public float GeodesicFromRoot;
            public Vector3 AnchorPos;
        }

        /// <summary>
        /// Returns the 12 outlet angular positions in degrees: <c>theta_k = k * 30 + 15</c>.
        /// </summary>
        public static IReadOnlyList<float> GetOutletAnglesDeg()
        {
            var angles = new float[PathCount];
            for (int k = 0; k < PathCount; k++)
                angles[k] = k * 30.0f + 15.0f;
            return angles;
        }

        /// <summary>
        /// Returns the asymmetric HV 3-phase cable harness and NTC/resolver sensor keep-out capsules,
        /// strictly decoupled from the bottom mounting flange and concentric O-ring grooves.
        /// </summary>
        public static ObstacleCapsule[] GetObstacleCapsules() => new[]
        {
            new ObstacleCapsule("HvPhaseRiser", new Vector3(0f, 43.0f, 0.0f), new Vector3(0f, 43.0f, 13.8f), 4.2f),
            new ObstacleCapsule("HvPhaseConduit", new Vector3(0f, 43.0f, 13.8f), new Vector3(0f, 102.0f, 13.8f), 4.2f),
            new ObstacleCapsule("SensorRiser", new Vector3(6.6f, 42.5f, 0.0f), new Vector3(6.6f, 42.5f, 13.8f), 2.4f),
            new ObstacleCapsule("SensorConduit", new Vector3(6.6f, 42.5f, 13.8f), new Vector3(6.6f, 102.0f, 13.8f), 2.4f)
        };

        /// <summary>
        /// Builds the 13 fixed build-direction-agnostic <see cref="VascularPort"/> descriptors (1 inlet + 12 outlets).
        /// </summary>
        public static IReadOnlyList<VascularPort> BuildVascularPorts(StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(targets);
            var ports = new List<VascularPort>(PathCount + 1)
            {
                new("inlet",
                    new Vector3(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, StatorCoolingRingConstants.DefaultInletZMm),
                    Vector3.UnitX,
                    targets.InletRadiusMm,
                    PathCount)
            };

            IReadOnlyList<float> anglesDeg = GetOutletAnglesDeg();
            for (int k = 0; k < PathCount; k++)
            {
                float rad = anglesDeg[k] * DegToRad;
                ports.Add(new VascularPort(
                    $"outlet_{k + 1:D2}",
                    new Vector3(targets.PitchCircleRadiusMm * MathF.Cos(rad), targets.PitchCircleRadiusMm * MathF.Sin(rad), StatorCoolingRingConstants.OutletKneeZMm),
                    Vector3.UnitZ,
                    targets.OutletRadiusMm,
                    1.0f));
            }

            return ports;
        }

        /// <summary>
        /// Samples a cubic Hermite spline between <paramref name="p0"/> and <paramref name="p1"/>
        /// with endpoint tangents <paramref name="t0"/> and <paramref name="t1"/> in pure C#.
        /// </summary>
        public static List<Vector3> SampleCubicHermite(
            Vector3 p0,
            Vector3 p1,
            Vector3 t0,
            Vector3 t1,
            int samples)
        {
            int count = Math.Max(2, samples);
            var result = new List<Vector3>(count);
            for (int i = 0; i < count; i++)
            {
                float u = i / (float)(count - 1);
                float u2 = u * u;
                float u3 = u2 * u;

                float h00 = 2f * u3 - 3f * u2 + 1f;
                float h10 = u3 - 2f * u2 + u;
                float h01 = -2f * u3 + 3f * u2;
                float h11 = u3 - u2;

                Vector3 pt = h00 * p0 + h10 * t0 + h01 * p1 + h11 * t1;
                if (result.Count == 0 || (pt - result[^1]).LengthSquared() > 1e-8f)
                    result.Add(pt);
            }

            if (result.Count == 1)
                result.Add(p1);
            else
                result[^1] = p1;

            return result;
        }

        /// <summary>
        /// Evaluates the locally scaled structural wall thickness for a channel of fluid radius <paramref name="fluidRadiusMm"/>.
        /// </summary>
        public static float EvaluateLocalWallThicknessMm(
            float fluidRadiusMm,
            StatorCoolingRingTargets targets,
            bool isInletNeck = false)
        {
            if (isInletNeck)
                return MathF.Max(4.2f, targets.WallThicknessMm + 1.5f);

            return Math.Clamp(
                targets.WallThicknessMm + 0.30f * MathF.Max(0f, fluidRadiusMm - targets.OutletRadiusMm),
                targets.WallThicknessMm,
                4.2f);
        }

        /// <summary>
        /// Evaluates the frame-invariant 45-degree self-supporting DfAM teardrop cross-section radius
        /// in world radial direction <paramref name="dirWorld"/>, seamlessly blending to a circle on vertical segments.
        /// </summary>
        public static float EvaluateTeardropCrossSectionRadius(
            float fluidRadiusMm,
            float aspect,
            Vector3 dirWorld,
            Vector3 localZ,
            float endCircularFade = 1.0f)
        {
            Vector3 unitDir = dirWorld.LengthSquared() > 1e-8f ? Vector3.Normalize(dirWorld) : Vector3.UnitZ;
            float localZZ = Math.Clamp(localZ.Z, -1f, 1f);
            float horizWeight = MathF.Sqrt(MathF.Max(0f, 1f - localZZ * localZZ)) * Math.Clamp(endCircularFade, 0f, 1f);

            float cosUp = unitDir.Z;
            float sinHoriz = MathF.Sqrt(MathF.Max(0f, 1f - cosUp * cosUp));

            float safeAspect = MathF.Max(0.25f, aspect);
            float sqrtAspect = MathF.Sqrt(safeAspect);
            float a = fluidRadiusMm / sqrtAspect;
            float b = fluidRadiusMm * sqrtAspect;

            float aEff = fluidRadiusMm + horizWeight * (a - fluidRadiusMm);
            float bEff = fluidRadiusMm + horizWeight * (b - fluidRadiusMm);

            float denomSq = MathF.Max(1e-6f, (bEff * sinHoriz) * (bEff * sinHoriz) + (aEff * cosUp) * (aEff * cosUp));
            float rEllipse = (aEff * bEff) / MathF.Sqrt(denomSq);

            if (cosUp <= 0f)
                return rEllipse;

            float roofScale = MathF.Sqrt(aEff * aEff + bEff * bEff);
            float rRoof = roofScale / MathF.Max(1e-4f, sinHoriz + cosUp);
            float rRoofCapped = MathF.Min(rRoof, 0.94f * roofScale);
            float rTeardrop = MathF.Max(rEllipse, rRoofCapped);
            return rEllipse + horizWeight * (rTeardrop - rEllipse);
        }

        /// <summary>
        /// Smooth fade mask (0 at inlet/outlet circular interfaces, 1 across interior printable sweeps).
        /// </summary>
        public static float EvaluateEndCircularFade(float u)
        {
            float clamped = Math.Clamp(u, 0f, 1f);
            float inletFade = SmoothStep(clamped / 0.12f);
            float outletFade = 1.0f - SmoothStep((clamped - 0.82f) / 0.18f);
            return inletFade * outletFade;
        }

        /// <summary>
        /// Builds the deterministic 1-to-12 v4 geodesic BOT/GCO vascular tree and derived 12-path diagnostics.
        /// </summary>
        public static VascularNetwork BuildVascularNetwork(
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(targets);

            StatorSdfContext sdf = CreateSdfContext(p, targets);
            float splitAngleDeg = 75.0f * p.UpperLowerSplitBias;
            float splitAngleRad = splitAngleDeg * DegToRad;

            // Partition outlets into Upper and Lower sides around the watershed
            var upperOutlets = new List<(int OutletIdx, float NormDeg, float UnwrappedRad, float AngFromInlet)>(PathCount);
            var lowerOutlets = new List<(int OutletIdx, float NormDeg, float UnwrappedRad, float AngFromInlet)>(PathCount);
            var isUpperOutlet = new bool[PathCount];
            int upperBoundaryIdx = -1;
            int lowerBoundaryIdx = -1;
            float bestUpperNorm = float.MaxValue;
            float bestLowerNorm = float.MinValue;

            for (int k = 0; k < PathCount; k++)
            {
                float normDeg = NormalizeAngleSignedDeg(sdf.OutletAnglesDeg[k]);
                bool up = normDeg > splitAngleDeg;
                isUpperOutlet[k] = up;
                if (up)
                {
                    if (normDeg < bestUpperNorm)
                    {
                        bestUpperNorm = normDeg;
                        upperBoundaryIdx = k;
                    }
                    float unwrappedRad = normDeg * DegToRad;
                    float angFromInlet = MathF.PI - unwrappedRad;
                    upperOutlets.Add((k, normDeg, unwrappedRad, angFromInlet));
                }
                else
                {
                    if (normDeg > bestLowerNorm)
                    {
                        bestLowerNorm = normDeg;
                        lowerBoundaryIdx = k;
                    }
                    float unwrappedRad = normDeg * DegToRad;
                    float angFromInlet = unwrappedRad + MathF.PI;
                    lowerOutlets.Add((k, normDeg, unwrappedRad, angFromInlet));
                }
            }

            upperOutlets.Sort((a, b) => a.AngFromInlet.CompareTo(b.AngFromInlet));
            lowerOutlets.Sort((a, b) => a.AngFromInlet.CompareTo(b.AngFromInlet));

            // Phase 1: Build 2.8 mm geometric clearance grid + precomputed capsule/angle fields
            GridCache grid = BuildClearanceGrid(sdf, targets);
            Vector3 inletRootPos = new(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, StatorCoolingRingConstants.DefaultInletZMm);
            float yImpulse = -0.45f * p.UpperLowerSplitBias;
            Vector3 rootSplitPos = ProjectPointToGridClearance(
                new Vector3(-82.5f, yImpulse, StatorCoolingRingConstants.DefaultInletZMm),
                targets.InletRadiusMm * 0.85f + 3.5f,
                p, targets, sdf);
            rootSplitPos.X = Math.Clamp(rootSplitPos.X, -83.2f, -77.5f);
            rootSplitPos.Y = Math.Clamp(rootSplitPos.Y, -0.60f, 0.60f);
            rootSplitPos.Z = StatorCoolingRingConstants.DefaultInletZMm;

            var landPoints = new Vector3[PathCount];
            for (int k = 0; k < PathCount; k++)
                landPoints[k] = new Vector3(sdf.OutletXY[k].X, sdf.OutletXY[k].Y, sdf.ZLandMm);

            float[] rootToOutletGeoDist = ComputeInitialGeodesicDistances(
                grid, rootSplitPos, landPoints, isUpperOutlet, splitAngleRad, p, targets);

            // Phase 2: Build deterministic planar binary BOT tree + Weiszfeld optimization + PathBalanceWeight guard
            var nodes = new List<MutableNode>(32);
            var edges = new List<MutableEdge>(32);

            var rootNode = new MutableNode
            {
                Id = 0,
                Kind = VascularTreeNodeKind.InletRoot,
                Position = inletRootPos,
                Tangent = Vector3.UnitX,
                SubtreeFlow = PathCount,
                UnwrappedAngleRad = MathF.PI,
                IsUpper = true
            };
            nodes.Add(rootNode);

            var splitNode = new MutableNode
            {
                Id = 1,
                Kind = VascularTreeNodeKind.Bifurcation,
                Position = rootSplitPos,
                Tangent = Vector3.UnitX,
                SubtreeFlow = PathCount,
                UnwrappedAngleRad = MathF.PI,
                IsUpper = true
            };
            nodes.Add(splitNode);

            var rootEdge = CreateEdge(
                id: 0,
                parentNodeId: rootNode.Id,
                childNodeId: splitNode.Id,
                flowWeight: PathCount,
                p: p,
                targets: targets);
            edges.Add(rootEdge);
            rootNode.ChildEdgeIds.Add(rootEdge.Id);
            splitNode.ParentEdgeId = rootEdge.Id;

            BuildSideBinaryTree(
                upperOutlets, isUpper: true, splitNode, rootToOutletGeoDist, landPoints, sdf, p, targets, nodes, edges);
            BuildSideBinaryTree(
                lowerOutlets, isUpper: false, splitNode, rootToOutletGeoDist, landPoints, sdf, p, targets, nodes, edges);

            // Optimize internal bifurcation positions with continuous Weiszfeld BOT + PathBalanceWeight guard + L_e<0.75mm guard
            OptimizeBifurcationNodesBot(nodes, edges, splitAngleRad, p, targets, sdf);

            // Route initial collision-free multi-radius A* edge polylines
            RouteInitialEdgePolylines(nodes, edges, grid, splitAngleRad, p, targets, sdf);

            // Phase 3: Continuous 3D PBD edge relaxation (55 active + 20 Gauss-Seidel clamp)
            RelaxTreeEdgesPbd(nodes, edges, splitAngleRad, p, targets, sdf);

            // Optional discrete far-side bridge edge (internal/Target flag, default = false)
            if (targets.EnableFarSideBridge && upperBoundaryIdx >= 0 && lowerBoundaryIdx >= 0)
            {
                AddOptionalFarSideBridgeEdge(nodes, edges, upperBoundaryIdx, lowerBoundaryIdx, p, targets, sdf);
            }

            // Phase 4: Exact tree 1D Blasius + Idelchik hydraulics & terminal pre-balancing
            ComputeTreeHydraulicsAndBalance(
                nodes, edges, sdf.OutletAnglesDeg, p, targets,
                out float[] outletLengths, out float[] outletResistances, out float[] outletBalanceFactors);

            // Build immutable VascularTree + derived 12 VascularPaths
            VascularTree tree = FreezeTree(nodes, edges);
            VascularPath[] paths = BuildDerivedPaths(nodes, edges, sdf.OutletAnglesDeg, isUpperOutlet, outletLengths, outletResistances, outletBalanceFactors);
            float meanSpread = ComputeMeanPairwiseSpread(paths);

            return new VascularNetwork(
                Tree: tree,
                Paths: paths,
                UpperCount: upperOutlets.Count,
                LowerCount: lowerOutlets.Count,
                SplitAngleDeg: splitAngleDeg,
                UpperBoundaryPathIndex: upperBoundaryIdx,
                LowerBoundaryPathIndex: lowerBoundaryIdx,
                MeanPairwiseCenterlineSpreadMm: meanSpread);
        }

        /// <summary>
        /// Evaluates analytical packaging dimensions, clearances, anti-sliver gaps, and v4 tree invariants from parameters.
        /// </summary>
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            IReadOnlyDictionary<string, float> parameters,
            ProjectConfig? project = null)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);
            StatorCoolingRingParams p = StatorCoolingRingParams.Read(parameters);
            VascularNetwork network = BuildVascularNetwork(p, targets);
            return EvaluateAnalyticalPackaging(network, p, targets);
        }

        /// <summary>
        /// Evaluates analytical packaging dimensions, clearances, anti-sliver gaps, and v4 tree invariants for a built <see cref="VascularNetwork"/>.
        /// </summary>
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            VascularNetwork network,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(network);
            ArgumentNullException.ThrowIfNull(targets);

            StatorSdfContext sdf = CreateSdfContext(p, targets);
            VascularTree tree = network.Tree;

            float minInnerRadius = float.MaxValue;
            float maxOuterRadius = targets.BoltCircleRadiusMm + StatorCoolingRingConstants.DefaultBoltDomeOuterRadiusMm;
            float maxTotalHeight = 0f;
            float minBoltClearance = float.MaxValue;
            float minObstacleClearance = float.MaxValue;
            float minBranchRadius = float.MaxValue;
            float minBendRadiusRatio = float.MaxValue;
            float minBifAngleDeg = float.MaxValue;
            float maxBifAngleDeg = 0f;

            int edgeCount = tree.Edges.Count;
            var edgeArcs = new float[edgeCount][];
            var edgeTotalLen = new float[edgeCount];

            for (int eIdx = 0; eIdx < edgeCount; eIdx++)
            {
                VascularTreeEdge edge = tree.Edges[eIdx];
                IReadOnlyList<Vector3> pts = edge.Points;
                IReadOnlyList<float> radii = edge.Radii;
                IReadOnlyList<float> fades = edge.EndCircularFades;
                int n = pts.Count;

                var arcs = new float[n];
                float total = 0f;
                for (int k = 1; k < n; k++)
                {
                    total += Vector3.Distance(pts[k], pts[k - 1]);
                    arcs[k] = total;
                }
                edgeArcs[eIdx] = arcs;
                edgeTotalLen[eIdx] = total;

                for (int k = 0; k < n; k++)
                {
                    Vector3 center = pts[k];
                    float rFluid = radii[k];
                    minBranchRadius = MathF.Min(minBranchRadius, rFluid);

                    if (center.Z < 0f)
                        continue;

                    Vector3 tangent = EstimateTangent(pts, k);
                    float wall = EvaluateLocalWallThicknessMm(rFluid, targets);
                    float endFade = fades[k];
                    bool includeInnerOuterXY = center.X >= StatorCoolingRingConstants.InletCorridorCutoffXMm;

                    float rTop = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, Vector3.UnitZ, tangent, endFade) + wall;
                    maxTotalHeight = MathF.Max(maxTotalHeight, center.Z + rTop);

                    if (includeInnerOuterXY)
                    {
                        float rCenterXY = MathF.Sqrt(center.X * center.X + center.Y * center.Y);
                        if (rCenterXY > 1e-4f)
                        {
                            Vector3 radialDirXY = new(center.X / rCenterXY, center.Y / rCenterXY, 0f);
                            float rOutward = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, radialDirXY, tangent, endFade) + wall;
                            float rInward = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -radialDirXY, tangent, endFade) + wall;
                            minInnerRadius = MathF.Min(minInnerRadius, rCenterXY - rInward);
                            maxOuterRadius = MathF.Max(maxOuterRadius, rCenterXY + rOutward);
                        }
                    }

                    minBoltClearance = MathF.Min(minBoltClearance, ComputeBoltClearance(
                        center, tangent, rFluid, wall, p.CrossSectionAspect, endFade, targets));
                    minObstacleClearance = MathF.Min(minObstacleClearance, ComputeObstacleClearance(
                        center, tangent, rFluid, wall, p.CrossSectionAspect, endFade, sdf.RawCapsules));

                    float rInletAxis = ComputeInletAxisDistance(center);
                    if (rInletAxis > 4.0f || center.X < -85.0f)
                    {
                        bool inCoaxialRoot = edge.Id == 0 && rInletAxis <= 4.0f;
                        if (!inCoaxialRoot)
                        {
                            float rBackX = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -Vector3.UnitX, tangent, endFade) + wall;
                            float hexClearance = (center.X - rBackX) - StatorCoolingRingConstants.HexBackXMm;
                            minObstacleClearance = MathF.Min(minObstacleClearance, hexClearance);
                        }
                    }
                }

                // Curvature radius ratio R_c / (2 * r_e) along interior points of edge
                float refDiameter = 2.0f * MathF.Max(0.5f, edge.MurrayRadiusMm);
                for (int k = 1; k < n - 1; k++)
                {
                    float rc = ComputeDiscreteCircumradius(pts[k - 1], pts[k], pts[k + 1]);
                    if (float.IsFinite(rc) && rc < 1e4f)
                    {
                        float ratio = rc / refDiameter;
                        minBendRadiusRatio = MathF.Min(minBendRadiusRatio, ratio);
                    }
                }
            }

            if (minBendRadiusRatio > 1e5f)
                minBendRadiusRatio = 10.0f;

            // Bifurcation Y-angles across all Bifurcation nodes
            int bifCount = 0;
            foreach (VascularTreeNode node in tree.Nodes)
            {
                if (node.Kind != VascularTreeNodeKind.Bifurcation || node.ChildEdgeIds.Count < 2)
                    continue;

                VascularTreeEdge c1 = tree.Edges[node.ChildEdgeIds[0]];
                VascularTreeEdge c2 = tree.Edges[node.ChildEdgeIds[1]];
                Vector3 t1 = EstimateInitialEdgeDirection(c1.Points);
                Vector3 t2 = EstimateInitialEdgeDirection(c2.Points);
                float angleDeg = MathF.Acos(Math.Clamp(Vector3.Dot(t1, t2), -1f, 1f)) * RadToDeg;
                minBifAngleDeg = MathF.Min(minBifAngleDeg, angleDeg);
                maxBifAngleDeg = MathF.Max(maxBifAngleDeg, angleDeg);
                bifCount++;
            }
            if (bifCount == 0)
            {
                minBifAngleDeg = 0f;
                maxBifAngleDeg = 0f;
            }

            // Self-intersection, unintended cross/merge, and anti-sliver evaluation directly on VascularTree.Edges
            int selfIntersectionCount = 0;
            int unintendedCrossOrMergeCount = 0;
            int sliverGapCount = 0;
            float minSliverGap = float.MaxValue;
            float minPositiveUnbundledGap = 99.0f;

            for (int i = 0; i < edgeCount; i++)
            {
                VascularTreeEdge ea = tree.Edges[i];
                int na = ea.Points.Count;
                float minBendArcThresh = MathF.PI * MathF.Max(
                    p.MinBendRadiusRatio * 2.0f * ea.MurrayRadiusMm,
                    ea.MurrayRadiusMm + EvaluateLocalWallThicknessMm(ea.MurrayRadiusMm, targets)) + 2.0f;

                // Same-edge arc-length-filtered self-collision
                for (int sa = 0; sa < na - 1; sa++)
                {
                    Vector3 pa = 0.5f * (ea.Points[sa] + ea.Points[sa + 1]);
                    float ra = 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]);
                    float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                        for (int sb = sa + 2; sb < na - 1; sb++)
                        {
                            float arcB = 0.5f * (edgeArcs[i][sb] + edgeArcs[i][sb + 1]);
                            if (arcB - arcA <= minBendArcThresh)
                                continue;

                            Vector3 a0 = ea.Points[sa], a1 = ea.Points[sa + 1];
                            Vector3 b0 = ea.Points[sb], b1 = ea.Points[sb + 1];
                            float halfSum = 0.5f * (Vector3.Distance(a0, a1) + Vector3.Distance(b0, b1)) + ea.MurrayRadiusMm + 2.5f;
                            if (Vector3.DistanceSquared(0.5f * (a0 + a1), 0.5f * (b0 + b1)) > halfSum * halfSum)
                                continue;

                            float d = SegmentToSegmentDistance(a0, a1, b0, b1, out _, out _);
                        float rb = 0.5f * (ea.Radii[sb] + ea.Radii[sb + 1]);
                        float fluidGap = d - ra - rb;
                        if (fluidGap < 0.0f)
                        {
                            selfIntersectionCount++;
                        }
                        else if (fluidGap < 2.0f)
                        {
                            sliverGapCount++;
                            minSliverGap = MathF.Min(minSliverGap, fluidGap);
                        }
                        else
                        {
                            minPositiveUnbundledGap = MathF.Min(minPositiveUnbundledGap, fluidGap);
                        }
                    }
                }

                // Pairwise distinct edges
                for (int j = i + 1; j < edgeCount; j++)
                {
                    VascularTreeEdge eb = tree.Edges[j];
                    int nb = eb.Points.Count;

                    bool shareParent = ea.ParentNodeId == eb.ParentNodeId;
                    bool parentChildAB = ea.ChildNodeId == eb.ParentNodeId;
                    bool parentChildBA = eb.ChildNodeId == ea.ParentNodeId;
                    bool shareChild = ea.ChildNodeId == eb.ChildNodeId;
                    bool isBridgePair = ea.IsBridgeEdge || eb.IsBridgeEdge;

                    float crotchLen = 0f;
                    if (shareParent)
                    {
                        float wallA = EvaluateLocalWallThicknessMm(ea.MurrayRadiusMm, targets);
                        float wallB = EvaluateLocalWallThicknessMm(eb.MurrayRadiusMm, targets);
                        float yDeg = Math.Clamp(p.TargetBranchAngleDeg, 22.0f, 68.0f);
                        Vector3 tA = EstimateInitialEdgeDirection(ea.Points);
                        Vector3 tB = EstimateInitialEdgeDirection(eb.Points);
                        float actualDeg = MathF.Acos(Math.Clamp(Vector3.Dot(tA, tB), -1f, 1f)) * RadToDeg;
                        float effDeg = MathF.Max(20.0f, MathF.Min(yDeg, actualDeg));
                        crotchLen = (ea.MurrayRadiusMm + wallA + eb.MurrayRadiusMm + wallB + 2.5f) /
                                    MathF.Max(0.25f, 2.0f * MathF.Sin(0.5f * effDeg * DegToRad));
                    }

                    bool pairCrossed = false;
                    for (int sa = 0; sa < na - 1; sa++)
                    {
                        float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                        float distFromParentA = arcA;
                        float distFromChildA = edgeTotalLen[i] - arcA;
                        float ra = 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]);

                        for (int sb = 0; sb < nb - 1; sb++)
                        {
                            float arcB = 0.5f * (edgeArcs[j][sb] + edgeArcs[j][sb + 1]);
                            float distFromParentB = arcB;
                            float distFromChildB = edgeTotalLen[j] - arcB;

                            if (shareParent && MathF.Max(distFromParentA, distFromParentB) <= crotchLen)
                                continue;
                            if (shareChild && MathF.Max(distFromChildA, distFromChildB) <= 10.0f)
                                continue;
                            if (parentChildAB)
                            {
                                float throughLen = distFromChildA + distFromParentB;
                                float thresh = MathF.PI * MathF.Max(ea.MurrayRadiusMm + EvaluateLocalWallThicknessMm(ea.MurrayRadiusMm, targets), 5.0f);
                                if (throughLen <= thresh)
                                    continue;
                            }
                            if (parentChildBA)
                            {
                                float throughLen = distFromParentA + distFromChildB;
                                float thresh = MathF.PI * MathF.Max(eb.MurrayRadiusMm + EvaluateLocalWallThicknessMm(eb.MurrayRadiusMm, targets), 5.0f);
                                if (throughLen <= thresh)
                                    continue;
                            }
                            if (isBridgePair && (ea.ParentNodeId == eb.ChildNodeId || ea.ChildNodeId == eb.ChildNodeId || eb.ParentNodeId == ea.ChildNodeId))
                                continue;

                            Vector3 a0 = ea.Points[sa], a1 = ea.Points[sa + 1];
                            Vector3 b0 = eb.Points[sb], b1 = eb.Points[sb + 1];
                            float maxRBound = 0.5f * (Vector3.Distance(a0, a1) + Vector3.Distance(b0, b1)) + ea.MurrayRadiusMm + eb.MurrayRadiusMm + 3.0f;
                            if (Vector3.DistanceSquared(0.5f * (a0 + a1), 0.5f * (b0 + b1)) > maxRBound * maxRBound)
                                continue;

                            float d = SegmentToSegmentDistance(a0, a1, b0, b1, out _, out _);
                            float rb = 0.5f * (eb.Radii[sb] + eb.Radii[sb + 1]);
                            float fluidGap = d - ra - rb;

                            if (fluidGap < 0.0f)
                            {
                                if (!pairCrossed)
                                {
                                    unintendedCrossOrMergeCount++;
                                    pairCrossed = true;
                                }
                            }
                            else if (fluidGap < 2.0f)
                            {
                                sliverGapCount++;
                                minSliverGap = MathF.Min(minSliverGap, fluidGap);
                            }
                            else
                            {
                                minPositiveUnbundledGap = MathF.Min(minPositiveUnbundledGap, fluidGap);
                            }
                        }
                    }
                }
            }

            float minUnbundledGap = sliverGapCount > 0 ? minSliverGap : minPositiveUnbundledGap;

            bool feasible =
                float.IsFinite(minInnerRadius) && minInnerRadius >= targets.MinInnerRadiusMm &&
                float.IsFinite(maxOuterRadius) && maxOuterRadius <= targets.MaxOuterRadiusMm &&
                float.IsFinite(maxTotalHeight) && maxTotalHeight <= targets.MaxTotalHeightMm &&
                float.IsFinite(minBoltClearance) && minBoltClearance >= targets.MinRequiredBoltClearanceMm &&
                float.IsFinite(minObstacleClearance) && minObstacleClearance >= targets.MinRequiredObstacleClearanceMm &&
                float.IsFinite(minBranchRadius) && minBranchRadius >= targets.MinBranchRadiusMm &&
                selfIntersectionCount == 0 &&
                unintendedCrossOrMergeCount == 0;

            return new StatorCoolingRingPackagingReport(
                InnerRadiusMm: minInnerRadius,
                OuterRadiusMm: maxOuterRadius,
                TotalHeightMm: maxTotalHeight,
                MinBoltClearanceMm: minBoltClearance,
                MinObstacleClearanceMm: minObstacleClearance,
                MinBranchRadiusMm: minBranchRadius,
                MinUnbundledGapMm: minUnbundledGap,
                SliverGapCount: sliverGapCount,
                IsFeasible: feasible,
                SelfIntersectionCount: selfIntersectionCount,
                UnintendedCrossOrMergeCount: unintendedCrossOrMergeCount,
                MinBendRadiusRatio: minBendRadiusRatio,
                MinBifurcationAngleDeg: minBifAngleDeg,
                MaxBifurcationAngleDeg: maxBifAngleDeg);
        }

        /// <summary>
        /// Builds collision-checked hourglass inter-tube stiffening rib segments directly from <see cref="VascularTree.Edges"/>,
        /// excluding sibling crotches at shared bifurcation nodes.
        /// </summary>
        public static IReadOnlyList<RibSegment> BuildInterTubeRibSegments(
            VascularNetwork network,
            StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(network);
            ArgumentNullException.ThrowIfNull(targets);

            ObstacleCapsule[] obstacles = GetObstacleCapsules();
            VascularTree tree = network.Tree;
            var sampledNodes = new List<(int EdgeId, int ParentNodeId, int ChildNodeId, float DistFromStart, float DistFromEnd, Vector3 Pos, float OuterR)>();

            foreach (VascularTreeEdge edge in tree.Edges)
            {
                if (edge.Points.Count < 3)
                    continue;

                float totalLen = 0f;
                for (int k = 1; k < edge.Points.Count; k++)
                    totalLen += Vector3.Distance(edge.Points[k], edge.Points[k - 1]);
                if (totalLen < 12.0f)
                    continue;

                float accum = 0f;
                float lastSampleArc = -100f;
                for (int k = 1; k < edge.Points.Count - 1; k++)
                {
                    accum += Vector3.Distance(edge.Points[k], edge.Points[k - 1]);
                    float distFromStart = accum;
                    float distFromEnd = totalLen - accum;
                    if (distFromStart < 6.0f || distFromEnd < 6.0f) continue;
                    if (edge.Points[k].Z < 9.0f) continue;
                    if (accum - lastSampleArc < 10.0f) continue;

                    float outerR = edge.Radii[k] + EvaluateLocalWallThicknessMm(edge.Radii[k], targets);
                    sampledNodes.Add((edge.Id, edge.ParentNodeId, edge.ChildNodeId, distFromStart, distFromEnd, edge.Points[k], outerR));
                    lastSampleArc = accum;
                }
            }

            var candidates = new List<(float WallGap, int EdgeA, int EdgeB, Vector3 A, Vector3 B)>();
            for (int a = 0; a < sampledNodes.Count; a++)
            {
                var na = sampledNodes[a];
                for (int b = a + 1; b < sampledNodes.Count; b++)
                {
                    var nb = sampledNodes[b];
                    if (na.EdgeId == nb.EdgeId) continue;

                    // Ignore sibling edges in the Y-crotch or parent-child junctions
                    if (na.ParentNodeId == nb.ParentNodeId && MathF.Max(na.DistFromStart, nb.DistFromStart) < 22.0f)
                        continue;
                    if ((na.ChildNodeId == nb.ParentNodeId && na.DistFromEnd + nb.DistFromStart < 18.0f) ||
                        (nb.ChildNodeId == na.ParentNodeId && nb.DistFromEnd + na.DistFromStart < 18.0f))
                        continue;

                    if (MathF.Abs(na.Pos.Z - nb.Pos.Z) > 16.0f) continue;

                    float dist = Vector3.Distance(na.Pos, nb.Pos);
                    float wallGap = dist - na.OuterR - nb.OuterR;
                    if (wallGap < 1.5f || wallGap > 24.0f) continue;

                    candidates.Add((wallGap, na.EdgeId, nb.EdgeId, na.Pos, nb.Pos));
                }
            }

            candidates.Sort((x, y) =>
            {
                int cmp = x.WallGap.CompareTo(y.WallGap);
                if (cmp != 0) return cmp;
                cmp = x.EdgeA.CompareTo(y.EdgeA);
                return cmp != 0 ? cmp : x.EdgeB.CompareTo(y.EdgeB);
            });

            var ribs = new List<RibSegment>(40);
            foreach (var cand in candidates)
            {
                if (ribs.Count >= 40) break;

                bool tooCloseToExisting = false;
                foreach (RibSegment existing in ribs)
                {
                    bool sameDir = Vector3.DistanceSquared(cand.A, existing.Start) < 100f &&
                                   Vector3.DistanceSquared(cand.B, existing.End) < 100f;
                    bool revDir = Vector3.DistanceSquared(cand.A, existing.End) < 100f &&
                                  Vector3.DistanceSquared(cand.B, existing.Start) < 100f;
                    if (sameDir || revDir)
                    {
                        tooCloseToExisting = true;
                        break;
                    }
                }
                if (tooCloseToExisting) continue;

                var seg = new RibSegment(cand.A, cand.B, 2.6f, 1.7f, 2.6f);
                if (IsSegmentCollisionFree(seg.Start, seg.End, seg.StartRadiusMm, seg.MidRadiusMm, seg.EndRadiusMm,
                        targets, obstacles, minZAllowed: 6.0f, minBoltClearanceExtra: 1.5f))
                {
                    ribs.Add(seg);
                }
            }

            return ribs;
        }

        /// <summary>
        /// Builds collision-checked adaptive load-path ribs from the 4 M5 DIN-912 domes and up to 6 flange anchors
        /// up to nearby elevated vascular nodes.
        /// </summary>
        public static IReadOnlyList<RibSegment> BuildAdaptiveSupportRibCurves(
            VascularNetwork network,
            StatorCoolingRingTargets targets)
        {
            ArgumentNullException.ThrowIfNull(network);
            ArgumentNullException.ThrowIfNull(targets);

            ObstacleCapsule[] obstacles = GetObstacleCapsules();
            var ribs = new List<RibSegment>(10);

            foreach (float deg in StatorCoolingRingConstants.BoltAnglesDeg)
            {
                float rad = deg * DegToRad;
                Vector3 start = new(74.5f * MathF.Cos(rad), 74.5f * MathF.Sin(rad), 6.5f);

                RibSegment? bestRib = FindBestCollisionFreeRibToNetwork(
                    start,
                    network,
                    targets,
                    obstacles,
                    startR: 2.8f,
                    midR: 2.5f,
                    endR: 2.2f,
                    minTargetZ: 12.0f,
                    maxDistance: 36.0f,
                    minZAllowed: 3.0f,
                    minBoltClearanceExtra: 0.0f);

                if (bestRib.HasValue)
                    ribs.Add(bestRib.Value);
            }

            float[] flangeAnchorAnglesDeg = { 30.0f, 120.0f, 150.0f, 210.0f, 270.0f, 330.0f };
            int flangeCount = 0;
            foreach (float deg in flangeAnchorAnglesDeg)
            {
                if (flangeCount >= 6) break;
                float rad = deg * DegToRad;
                Vector3 start = new(targets.PitchCircleRadiusMm * MathF.Cos(rad), targets.PitchCircleRadiusMm * MathF.Sin(rad), 5.5f);

                RibSegment? bestRib = FindBestCollisionFreeRibToNetwork(
                    start,
                    network,
                    targets,
                    obstacles,
                    startR: 2.5f,
                    midR: 1.9f,
                    endR: 2.2f,
                    minTargetZ: 20.0f,
                    maxDistance: 34.0f,
                    minZAllowed: 2.5f,
                    minBoltClearanceExtra: 1.5f);

                if (bestRib.HasValue)
                {
                    ribs.Add(bestRib.Value);
                    flangeCount++;
                }
            }

            return ribs;
        }

        // =====================================================================
        // Phase 1: Stator SDF Context, 2.8 mm Clearance Grid & Geodesics
        // =====================================================================

        private static StatorSdfContext CreateSdfContext(
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            IReadOnlyList<float> anglesDeg = GetOutletAnglesDeg();
            var outletAngles = new float[PathCount];
            var outletXY = new Vector2[PathCount];
            for (int k = 0; k < PathCount; k++)
            {
                outletAngles[k] = anglesDeg[k];
                float rad = anglesDeg[k] * DegToRad;
                outletXY[k] = new Vector2(targets.PitchCircleRadiusMm * MathF.Cos(rad), targets.PitchCircleRadiusMm * MathF.Sin(rad));
            }

            float rTerm = targets.OutletRadiusMm * p.BaseChannelScale;
            float minBendTerminal = p.MinBendRadiusRatio * 2.0f * MathF.Max(targets.OutletRadiusMm, rTerm);
            float rLand = MathF.Max(minBendTerminal, 5.5f);
            float wallOut = EvaluateLocalWallThicknessMm(targets.OutletRadiusMm, targets);
            float zLand = Math.Clamp(
                StatorCoolingRingConstants.OutletKneeZMm + rLand,
                StatorCoolingRingConstants.DefaultFlangeHeightMm + targets.OutletRadiusMm + wallOut + 1.5f,
                targets.MaxTotalHeightMm - 10.0f);

            var radialKeepIn = new StatorRadialKeepInSdf(targets.MinInnerRadiusMm, targets.MaxOuterRadiusMm);
            var axialKeepIn = new StatorAxialKeepInSdf(
                StatorCoolingRingConstants.DefaultFlangeHeightMm,
                targets.MaxTotalHeightMm,
                outletXY,
                funnelRadius: 7.5f,
                zLandMax: zLand + 1.0f);
            var ringKeepIn = new StatorRingKeepInSdf(radialKeepIn, axialKeepIn);

            var boltObstacles = new VerticalCylinderObstacleSdf[StatorCoolingRingConstants.BoltAnglesDeg.Length];
            for (int b = 0; b < StatorCoolingRingConstants.BoltAnglesDeg.Length; b++)
            {
                float bRad = StatorCoolingRingConstants.BoltAnglesDeg[b] * DegToRad;
                boltObstacles[b] = new VerticalCylinderObstacleSdf(
                    targets.BoltCircleRadiusMm * MathF.Cos(bRad),
                    targets.BoltCircleRadiusMm * MathF.Sin(bRad),
                    0f,
                    targets.MaxTotalHeightMm,
                    targets.BoltKeepOutRadiusMm);
            }

            ObstacleCapsule[] rawCapsules = GetObstacleCapsules();
            var capsuleObstacles = new CapsuleObstacleSdf[rawCapsules.Length];
            for (int c = 0; c < rawCapsules.Length; c++)
                capsuleObstacles[c] = new CapsuleObstacleSdf(rawCapsules[c]);

            var sw24 = new Sw24HexPlaneObstacleSdf(StatorCoolingRingConstants.HexBackXMm);

            return new StatorSdfContext(
                RadialKeepIn: radialKeepIn,
                AxialKeepIn: axialKeepIn,
                RingKeepIn: ringKeepIn,
                BoltObstacles: boltObstacles,
                CapsuleObstacles: capsuleObstacles,
                Sw24Obstacle: sw24,
                RawCapsules: rawCapsules,
                OutletXY: outletXY,
                OutletAnglesDeg: outletAngles,
                ZLandMm: zLand,
                RLandMm: rLand);
        }

        private sealed class GridCache
        {
            public readonly float[] Phi = new float[GridTotalCells];
            public readonly float[] ObsDist = new float[GridTotalCells];
            public readonly float[] Theta = new float[GridTotalCells];
            public readonly float[] CosTheta = new float[GridTotalCells];
        }

        private static GridCache BuildClearanceGrid(StatorSdfContext sdf, StatorCoolingRingTargets targets)
        {
            var grid = new GridCache();
            float[] phi = grid.Phi;
            float[] obsDist = grid.ObsDist;
            float[] thetaArr = grid.Theta;
            float[] cosArr = grid.CosTheta;

            for (int iz = 0; iz < GridNz; iz++)
            {
                float z = GridOriginZ + iz * GridSpacing;
                int zOff = iz * GridNy * GridNx;
                for (int iy = 0; iy < GridNy; iy++)
                {
                    float y = GridOriginXY + iy * GridSpacing;
                    int yOff = zOff + iy * GridNx;
                    for (int ix = 0; ix < GridNx; ix++)
                    {
                        float x = GridOriginXY + ix * GridSpacing;
                        int idx = yOff + ix;

                        // Fast radial pre-cull far outside ring
                        float rSq = x * x + y * y;
                        if (rSq < 40.0f * 40.0f || rSq > 100.0f * 100.0f)
                        {
                            phi[idx] = -20.0f;
                            continue;
                        }

                        Vector3 pos = new(x, y, z);
                        float d = sdf.RingKeepIn.EvaluateDistanceAndGradient(pos, out _);
                        for (int b = 0; b < sdf.BoltObstacles.Length; b++)
                            d = MathF.Min(d, sdf.BoltObstacles[b].EvaluateDistanceAndGradient(pos, out _) - targets.MinRequiredBoltClearanceMm);
                        for (int c = 0; c < sdf.CapsuleObstacles.Length; c++)
                            d = MathF.Min(d, sdf.CapsuleObstacles[c].EvaluateDistanceAndGradient(pos, out _) - targets.MinRequiredObstacleClearanceMm);
                        d = MathF.Min(d, sdf.Sw24Obstacle.EvaluateDistanceAndGradient(pos, out _) - (targets.MinRequiredObstacleClearanceMm + 1.0f));
                        phi[idx] = d;

                        // Precompute obstacle distance and cylindrical angle for fast A* transition evaluation
                        float minCap = float.MaxValue;
                        for (int c = 0; c < sdf.RawCapsules.Length; c++)
                            minCap = MathF.Min(minCap, DistancePointToSegment(pos, sdf.RawCapsules[c].Start, sdf.RawCapsules[c].End) - sdf.RawCapsules[c].RadiusMm);
                        obsDist[idx] = minCap;

                        float th = MathF.Atan2(y, x);
                        thetaArr[idx] = th;
                        cosArr[idx] = MathF.Cos(th);
                    }
                }
            }
            return grid;
        }

        private static float[] ComputeInitialGeodesicDistances(
            GridCache grid,
            Vector3 rootSplitPos,
            Vector3[] landPoints,
            bool[] isUpperOutlet,
            float splitAngleRad,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            var result = new float[PathCount];
            int startCell = WorldToGridIndex(rootSplitPos);
            float repReqClearance = targets.OutletRadiusMm * p.BaseChannelScale * 1.4f + targets.WallThicknessMm;
            float[] phiGrid = grid.Phi;

            for (int side = 0; side < 2; side++)
            {
                bool targetUpper = side == 0;
                int remaining = 0;
                var targetCells = new int[PathCount];
                for (int k = 0; k < PathCount; k++)
                {
                    if (isUpperOutlet[k] == targetUpper)
                    {
                        targetCells[k] = WorldToGridIndex(landPoints[k]);
                        remaining++;
                    }
                    else
                    {
                        targetCells[k] = -1;
                    }
                }

                if (remaining == 0) continue;

                var dist = new float[GridTotalCells];
                Array.Fill(dist, float.MaxValue);
                var visited = new bool[GridTotalCells];
                var heap = new BinaryMinHeap(4096);

                dist[startCell] = 0f;
                heap.Push(startCell, 0f);

                int settledTargets = 0;
                while (heap.Count > 0 && settledTargets < remaining)
                {
                    int cur = heap.Pop();
                    if (visited[cur]) continue;
                    visited[cur] = true;

                    for (int k = 0; k < PathCount; k++)
                    {
                        if (targetCells[k] == cur)
                        {
                            result[k] = dist[cur];
                            settledTargets++;
                        }
                    }

                    DecodeGridIndex(cur, out int cx, out int cy, out int cz);
                    Vector3 pCur = GridIndexToWorld(cx, cy, cz);
                    float dCur = dist[cur];

                    for (int dz = -1; dz <= 1; dz++)
                    {
                        int nz = cz + dz;
                        if (nz < 0 || nz >= GridNz) continue;
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int ny = cy + dy;
                            if (ny < 0 || ny >= GridNy) continue;
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                if (dx == 0 && dy == 0 && dz == 0) continue;
                                int nx = cx + dx;
                                if (nx < 0 || nx >= GridNx) continue;

                                int nxt = (nz * GridNy + ny) * GridNx + nx;
                                if (visited[nxt]) continue;

                                float phiNxt = phiGrid[nxt];
                                if (phiNxt < -1.5f) continue;

                                Vector3 pNxt = GridIndexToWorld(nx, ny, nz);
                                if (!IsOnSideWithMarginRad(grid.Theta[nxt], targetUpper, splitAngleRad, marginRad: 0.14f) &&
                                    Vector3.DistanceSquared(pNxt, rootSplitPos) > 12.0f * 12.0f)
                                    continue;

                                float stepCost = EvaluateGridTransitionCost(
                                    pCur, pNxt, nxt, grid, repReqClearance, targetUpper, splitAngleRad, p);
                                float nd = dCur + stepCost;
                                if (nd < dist[nxt])
                                {
                                    dist[nxt] = nd;
                                    heap.Push(nxt, nd);
                                }
                            }
                        }
                    }
                }

                // Fallback for any unreached cell
                for (int k = 0; k < PathCount; k++)
                {
                    if (isUpperOutlet[k] == targetUpper && (result[k] <= 0f || result[k] >= float.MaxValue * 0.5f))
                        result[k] = Vector3.Distance(rootSplitPos, landPoints[k]) * 1.25f;
                }
            }

            return result;
        }

        private static float EvaluateGridTransitionCost(
            Vector3 pCur,
            Vector3 pNxt,
            int nxtIdx,
            GridCache grid,
            float reqClearance,
            bool isUpper,
            float splitAngleRad,
            StatorCoolingRingParams p)
        {
            float stepLen = Vector3.Distance(pCur, pNxt);
            float mult = 1.0f;
            float phiNxt = grid.Phi[nxtIdx];

            // 1. Multi-radius clearance corridor potential
            if (phiNxt < reqClearance)
            {
                float deficit = (reqClearance - phiNxt) / GridSpacing;
                mult += 6.5f * deficit * deficit + 2.0f * deficit;
            }
            else if (phiNxt < reqClearance + 2.5f)
            {
                float soft = (reqClearance + 2.5f - phiNxt) / 2.5f;
                mult += 0.35f * soft * soft;
            }

            // 2. Continuous elevation potential (precomputed cos(theta))
            float zTarget = p.ElevationBaseMm + p.ElevationTiltMm * 0.5f * (1.0f + grid.CosTheta[nxtIdx]);
            float dzElev = (pNxt.Z - zTarget) / 14.0f;
            mult += 0.08f * dzElev * dzElev;

            // 3. ObstacleOverpassBias Z-anisotropy near HV/Sensor capsules (precomputed obsDist)
            float minObsDist = grid.ObsDist[nxtIdx];
            if (minObsDist < 22.0f)
            {
                float wNear = 1.0f - Math.Clamp(minObsDist / 22.0f, 0f, 1f);
                if (p.ObstacleOverpassBias >= 0f)
                {
                    if (pNxt.Z < pCur.Z)
                        mult += 0.35f * wNear * p.ObstacleOverpassBias;
                    if (pNxt.Z < 24.0f)
                        mult += 0.45f * wNear * p.ObstacleOverpassBias * ((24.0f - pNxt.Z) / 10.0f);
                }
                else
                {
                    float negBias = -p.ObstacleOverpassBias;
                    if (pNxt.Z > pCur.Z)
                        mult += 0.25f * wNear * negBias;
                }
            }

            // 4. Virtual watershed soft repulsion (precomputed theta)
            float theta = grid.Theta[nxtIdx];
            float angDistToSplit = MathF.Abs(NormalizeAngleSignedRad(theta - splitAngleRad));
            if (angDistToSplit < 0.32f && pNxt.X > -50.0f)
            {
                float wSplit = (0.32f - angDistToSplit) / 0.32f;
                mult += 0.45f * wSplit * wSplit;
            }

            // Slight inlet split side nudge
            if (pNxt.X < -65.0f)
            {
                float expectedSign = isUpper ? 1.0f : -1.0f;
                if (pNxt.Y * expectedSign < -0.5f)
                    mult += 1.5f;
            }

            return stepLen * mult;
        }

        private static bool IsOnSideWithMarginRad(float theta, bool isUpper, float splitAngleRad, float marginRad)
        {
            float rel = NormalizeAngleSignedRad(theta - splitAngleRad);
            // At inlet (near +-PI), both sides originate from splitNode
            if (MathF.Abs(MathF.Abs(rel) - MathF.PI) < 0.35f)
                return true;
            return isUpper ? rel >= -marginRad : rel <= marginRad;
        }

        // =====================================================================
        // Phase 2: Deterministic Planar BOT Tree & PathBalanceWeight Guard
        // =====================================================================

        private static void BuildSideBinaryTree(
            List<(int OutletIdx, float NormDeg, float UnwrappedRad, float AngFromInlet)> sideOutlets,
            bool isUpper,
            MutableNode splitNode,
            float[] rootToOutletGeoDist,
            Vector3[] landPoints,
            StatorSdfContext sdf,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            List<MutableNode> nodes,
            List<MutableEdge> edges)
        {
            if (sideOutlets.Count == 0)
                return;

            var clusters = new List<ClusterItem>(sideOutlets.Count);
            foreach (var o in sideOutlets)
            {
                var termNode = new MutableNode
                {
                    Id = nodes.Count,
                    Kind = VascularTreeNodeKind.OutletTerminal,
                    Position = new Vector3(sdf.OutletXY[o.OutletIdx].X, sdf.OutletXY[o.OutletIdx].Y, StatorCoolingRingConstants.OutletKneeZMm),
                    Tangent = -Vector3.UnitZ,
                    OutletIndex = o.OutletIdx,
                    SubtreeFlow = 1.0f,
                    UnwrappedAngleRad = o.UnwrappedRad,
                    IsUpper = isUpper
                };
                nodes.Add(termNode);

                clusters.Add(new ClusterItem
                {
                    NodeId = termNode.Id,
                    FlowWeight = 1.0f,
                    UnwrappedAngleRad = o.UnwrappedRad,
                    GeodesicFromRoot = rootToOutletGeoDist[o.OutletIdx],
                    AnchorPos = landPoints[o.OutletIdx]
                });
            }

            // Fixed reference alpha for planar agglomerative clustering so small BranchingAlpha changes don't cause discrete topology flips
            const float TopologyAlphaRef = 0.68f;
            float rootAng = isUpper ? MathF.PI : -MathF.PI;

            while (clusters.Count > 1)
            {
                int bestIdx = 0;
                float bestScore = float.NegativeInfinity;

                for (int i = 0; i < clusters.Count - 1; i++)
                {
                    ClusterItem a = clusters[i];
                    ClusterItem b = clusters[i + 1];
                    float qSum = a.FlowWeight + b.FlowWeight;

                    float midAng = 0.5f * (a.UnwrappedAngleRad + b.UnwrappedAngleRad);
                    // Pull junction proximally toward root along ring arc
                    float jAng = midAng + 0.25f * (rootAng - midAng);
                    float rAvg = 0.5f * (MathF.Sqrt(a.AnchorPos.X * a.AnchorPos.X + a.AnchorPos.Y * a.AnchorPos.Y) +
                                         MathF.Sqrt(b.AnchorPos.X * b.AnchorPos.X + b.AnchorPos.Y * b.AnchorPos.Y));
                    rAvg = Math.Clamp(rAvg, targets.MinInnerRadiusMm + 12.0f, targets.BoltCircleRadiusMm - 14.0f);
                    float zJ = p.ElevationBaseMm + p.ElevationTiltMm * 0.5f * (1.0f + MathF.Cos(jAng));
                    Vector3 jPos = new(rAvg * MathF.Cos(jAng), rAvg * MathF.Sin(jAng), zJ);

                    float dRootJ = MathF.Max(10.0f, 0.5f * (a.GeodesicFromRoot + b.GeodesicFromRoot) - rAvg * MathF.Abs(midAng - jAng));
                    float dJA = RingArcDistance(jPos, a.AnchorPos);
                    float dJB = RingArcDistance(jPos, b.AnchorPos);

                    float separateCost = MathF.Pow(a.FlowWeight, TopologyAlphaRef) * a.GeodesicFromRoot +
                                         MathF.Pow(b.FlowWeight, TopologyAlphaRef) * b.GeodesicFromRoot;
                    float mergedCost = MathF.Pow(qSum, TopologyAlphaRef) * dRootJ +
                                       MathF.Pow(a.FlowWeight, TopologyAlphaRef) * dJA +
                                       MathF.Pow(b.FlowWeight, TopologyAlphaRef) * dJB;
                    float saving = separateCost - mergedCost;

                    if (saving > bestScore)
                    {
                        bestScore = saving;
                        bestIdx = i;
                    }
                }

                ClusterItem left = clusters[bestIdx];
                ClusterItem right = clusters[bestIdx + 1];

                float mergedFlow = left.FlowWeight + right.FlowWeight;
                float angDiff = right.UnwrappedAngleRad - left.UnwrappedAngleRad;
                float jAngle = left.UnwrappedAngleRad + 0.35f * angDiff;
                float jR = Math.Clamp(targets.PitchCircleRadiusMm - 6.5f, targets.MinInnerRadiusMm + 12.0f, targets.BoltCircleRadiusMm - 16.0f);
                float jZ = Math.Max(sdf.ZLandMm + 7.5f, p.ElevationBaseMm + p.ElevationTiltMm * 0.5f * (1.0f + MathF.Cos(jAngle)));
                Vector3 bifPos = ProjectPointToGridClearance(
                    new Vector3(jR * MathF.Cos(jAngle), jR * MathF.Sin(jAngle), jZ),
                    ComputeMurrayRadius(mergedFlow, p, targets) + 3.5f,
                    p, targets, sdf);

                var bifNode = new MutableNode
                {
                    Id = nodes.Count,
                    Kind = VascularTreeNodeKind.Bifurcation,
                    Position = bifPos,
                    Tangent = new Vector3(-MathF.Sin(jAngle) * (isUpper ? -1f : 1f), MathF.Cos(jAngle) * (isUpper ? -1f : 1f), 0f),
                    SubtreeFlow = mergedFlow,
                    UnwrappedAngleRad = jAngle,
                    IsUpper = isUpper
                };
                nodes.Add(bifNode);

                MutableEdge eLeft = CreateEdge(edges.Count, bifNode.Id, left.NodeId, left.FlowWeight, p, targets);
                edges.Add(eLeft);
                nodes[left.NodeId].ParentEdgeId = eLeft.Id;
                bifNode.ChildEdgeIds.Add(eLeft.Id);

                MutableEdge eRight = CreateEdge(edges.Count, bifNode.Id, right.NodeId, right.FlowWeight, p, targets);
                edges.Add(eRight);
                nodes[right.NodeId].ParentEdgeId = eRight.Id;
                bifNode.ChildEdgeIds.Add(eRight.Id);

                float dRootEst = MathF.Max(10.0f, MathF.Min(left.GeodesicFromRoot, right.GeodesicFromRoot) - 12.0f);
                clusters[bestIdx] = new ClusterItem
                {
                    NodeId = bifNode.Id,
                    FlowWeight = mergedFlow,
                    UnwrappedAngleRad = jAngle,
                    GeodesicFromRoot = dRootEst,
                    AnchorPos = bifPos
                };
                clusters.RemoveAt(bestIdx + 1);
            }

            // Connect remaining single cluster root to splitNode
            ClusterItem top = clusters[0];
            MutableEdge trunkEdge = CreateEdge(edges.Count, splitNode.Id, top.NodeId, top.FlowWeight, p, targets);
            edges.Add(trunkEdge);
            nodes[top.NodeId].ParentEdgeId = trunkEdge.Id;
            splitNode.ChildEdgeIds.Add(trunkEdge.Id);
        }

        private static MutableEdge CreateEdge(
            int id,
            int parentNodeId,
            int childNodeId,
            float flowWeight,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            float rMurray = ComputeMurrayRadius(flowWeight, p, targets);
            float wall = EvaluateLocalWallThicknessMm(rMurray, targets);
            float minBend = p.MinBendRadiusRatio * 2.0f * rMurray;
            return new MutableEdge
            {
                Id = id,
                ParentNodeId = parentNodeId,
                ChildNodeId = childNodeId,
                FlowWeight = flowWeight,
                MurrayRadiusMm = rMurray,
                RequiredWallMm = wall,
                MinBendRadiusMm = minBend
            };
        }

        private static float ComputeMurrayRadius(
            float flowWeight,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            float raw = targets.OutletRadiusMm * p.BaseChannelScale * MathF.Pow(MathF.Max(1.0f, flowWeight), 1.0f / p.MurrayExponent);
            return Math.Clamp(raw, 0.5f, 30.0f);
        }

        private static void OptimizeBifurcationNodesBot(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float splitAngleRad,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            const int WeiszfeldIterations = 36;
            float alpha = p.BranchingAlpha;
            var swapCount = new int[nodes.Count];

            // Precompute child-angle positions for terminal nodes (at Z_land so Weiszfeld works in the ring plane)
            var effectivePos = new Vector3[nodes.Count];
            for (int i = 0; i < nodes.Count; i++)
            {
                effectivePos[i] = nodes[i].Kind == VascularTreeNodeKind.OutletTerminal
                    ? new Vector3(nodes[i].Position.X, nodes[i].Position.Y, sdf.ZLandMm + 3.0f)
                    : nodes[i].Position;
            }

            // Compute Blasius resistance slope R' = Q^1.75 / D^4.75 to enforce PathBalanceWeight sign guard (n < 2.714)
            var edgeResistancePerMm = new float[edges.Count];
            for (int e = 0; e < edges.Count; e++)
            {
                float d = MathF.Max(1.0f, 2.0f * edges[e].MurrayRadiusMm);
                edgeResistancePerMm[e] = MathF.Pow(edges[e].FlowWeight, 1.75f) / MathF.Pow(d, 4.75f);
            }

            for (int iter = 0; iter < WeiszfeldIterations; iter++)
            {
                // Estimate current 1D path resistances for PathBalanceWeight upstream pull
                float[]? pathDp = null;
                float meanDp = 0f;
                if (p.PathBalanceWeight > 1e-4f && iter >= 8 && iter % 4 == 0)
                {
                    pathDp = EstimateChordPathResistances(nodes, edges, effectivePos, edgeResistancePerMm, out meanDp);
                }

                // Process internal bifurcation nodes (excluding splitNode id=1 which has bounded adjustments)
                for (int nId = 2; nId < nodes.Count; nId++)
                {
                    MutableNode v = nodes[nId];
                    if (v.Kind != VascularTreeNodeKind.Bifurcation || v.ParentEdgeId < 0 || v.ChildEdgeIds.Count < 2)
                        continue;

                    MutableEdge pe = edges[v.ParentEdgeId];
                    MutableEdge c1 = edges[v.ChildEdgeIds[0]];
                    MutableEdge c2 = edges[v.ChildEdgeIds[1]];

                    MutableNode np = nodes[pe.ParentNodeId];
                    MutableNode n1 = nodes[c1.ChildNodeId];
                    MutableNode n2 = nodes[c2.ChildNodeId];

                    float angP = np.Id == 1 ? (v.IsUpper ? MathF.PI : -MathF.PI) : np.UnwrappedAngleRad;
                    float ang1 = n1.UnwrappedAngleRad;
                    float ang2 = n2.UnwrappedAngleRad;

                    float rV = MathF.Sqrt(effectivePos[nId].X * effectivePos[nId].X + effectivePos[nId].Y * effectivePos[nId].Y);
                    float rP = MathF.Sqrt(effectivePos[np.Id].X * effectivePos[np.Id].X + effectivePos[np.Id].Y * effectivePos[np.Id].Y);
                    float r1 = MathF.Sqrt(effectivePos[n1.Id].X * effectivePos[n1.Id].X + effectivePos[n1.Id].Y * effectivePos[n1.Id].Y);
                    float r2 = MathF.Sqrt(effectivePos[n2.Id].X * effectivePos[n2.Id].X + effectivePos[n2.Id].Y * effectivePos[n2.Id].Y);

                    float dP = RingCylindricalDist(v.UnwrappedAngleRad, rV, effectivePos[nId].Z, angP, rP, effectivePos[np.Id].Z);
                    float d1 = RingCylindricalDist(v.UnwrappedAngleRad, rV, effectivePos[nId].Z, ang1, r1, effectivePos[n1.Id].Z);
                    float d2 = RingCylindricalDist(v.UnwrappedAngleRad, rV, effectivePos[nId].Z, ang2, r2, effectivePos[n2.Id].Z);

                    float wP = MathF.Pow(pe.FlowWeight, alpha) * (1.0f + 1.35f * MathF.Pow(alpha, 1.4f)) / MathF.Max(3.0f, dP);
                    float w1 = MathF.Pow(c1.FlowWeight, alpha) / MathF.Max(3.0f, d1);
                    float w2 = MathF.Pow(c2.FlowWeight, alpha) / MathF.Max(3.0f, d2);
                    float wSum = wP + w1 + w2;

                    float nextAng = (wP * angP + w1 * ang1 + w2 * ang2) / wSum;
                    float nextR = (wP * rP + w1 * r1 + w2 * r2) / wSum;
                    float nextZ = (wP * effectivePos[np.Id].Z + w1 * effectivePos[n1.Id].Z + w2 * effectivePos[n2.Id].Z) / wSum;

                    // Blend continuous elevation target + ObstacleOverpassBias
                    float elevTarget = EvaluateContinuousElevationTarget(
                        new Vector3(nextR * MathF.Cos(nextAng), nextR * MathF.Sin(nextAng), nextZ), p, sdf);
                    nextZ = nextZ + 0.25f * (elevTarget - nextZ);

                    // PathBalanceWeight (beta) upstream pull ONLY if R'_child > R'_parent (n < 2.714) and subtree dp < meanDp
                    if (pathDp != null && p.PathBalanceWeight > 1e-4f)
                    {
                        float subDeficit = ComputeSubtreeShortDeficit(nodes, edges, nId, pathDp, meanDp);
                        if (subDeficit > 0.02f)
                        {
                            float avgChildSlope = 0.5f * (edgeResistancePerMm[c1.Id] + edgeResistancePerMm[c2.Id]);
                            if (avgChildSlope > edgeResistancePerMm[pe.Id] * 1.005f)
                            {
                                float pullFrac = Math.Clamp(0.32f * p.PathBalanceWeight * subDeficit, 0f, 0.35f);
                                nextAng += pullFrac * (angP - nextAng);
                                nextR += pullFrac * (rP - nextR);
                            }
                        }
                    }

                    // Keep angular ordering strictly monotone between parent and children on its side
                    float minA = MathF.Min(ang1, ang2);
                    float maxA = MathF.Max(ang1, ang2);
                    float boundMin = MathF.Min(angP, minA);
                    float boundMax = MathF.Max(angP, maxA);
                    nextAng = Math.Clamp(nextAng, boundMin, boundMax);

                    // Keep within ring annulus and SDF clearance (thick trunks split before narrow gaps)
                    float reqClear = pe.MurrayRadiusMm + pe.RequiredWallMm + 2.2f;
                    float minAllowedR = targets.MinInnerRadiusMm + reqClear;
                    float maxAllowedR = targets.BoltCircleRadiusMm - targets.BoltKeepOutRadiusMm - targets.MinRequiredBoltClearanceMm - reqClear * 0.6f;
                    nextR = minAllowedR <= maxAllowedR
                        ? Math.Clamp(nextR, minAllowedR, maxAllowedR)
                        : 0.5f * (minAllowedR + maxAllowedR);

                    float minAllowedZ = sdf.ZLandMm + 5.5f;
                    float maxAllowedZ = targets.MaxTotalHeightMm - reqClear - 1.0f;
                    nextZ = minAllowedZ <= maxAllowedZ
                        ? Math.Clamp(nextZ, minAllowedZ, maxAllowedZ)
                        : 0.5f * (minAllowedZ + maxAllowedZ);

                    Vector3 candidate = new(nextR * MathF.Cos(nextAng), nextR * MathF.Sin(nextAng), nextZ);
                    candidate = ProjectPointToGridClearance(candidate, reqClear, p, targets, sdf);

                    // Keep minimum spacing from OutletTerminals and splitNode
                    if (Vector3.Distance(candidate, effectivePos[n1.Id]) < 9.0f || Vector3.Distance(candidate, effectivePos[n2.Id]) < 9.0f)
                        candidate = Vector3.Lerp(effectivePos[nId], candidate, 0.35f);

                    float cR = MathF.Sqrt(candidate.X * candidate.X + candidate.Y * candidate.Y);
                    float cAng = MathF.Atan2(candidate.Y, candidate.X);
                    if (v.IsUpper && cAng < splitAngleRad) cAng += 2.0f * MathF.PI;
                    if (!v.IsUpper && cAng > splitAngleRad) cAng -= 2.0f * MathF.PI;

                    effectivePos[nId] = Vector3.Lerp(effectivePos[nId], candidate, 0.55f);
                    v.Position = effectivePos[nId];
                    v.UnwrappedAngleRad = cAng;
                }

                // Optional NNI edge-collapse guard: ONLY if internal edge L_e < 0.75 mm, max 1 swap/node, and genuine separation improvement
                if (iter == WeiszfeldIterations - 6)
                {
                    TryGuardedEdgeCollapseSwaps(nodes, edges, effectivePos, alpha, swapCount, p, targets);
                }
            }

            // Finalize node positions and tangent hints
            for (int nId = 2; nId < nodes.Count; nId++)
            {
                if (nodes[nId].Kind == VascularTreeNodeKind.Bifurcation)
                    nodes[nId].Position = effectivePos[nId];
            }
        }

        private static void TryGuardedEdgeCollapseSwaps(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            Vector3[] effectivePos,
            float alpha,
            int[] swapCount,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            const float CollapseThresholdMm = 0.75f;
            for (int eId = 0; eId < edges.Count; eId++)
            {
                MutableEdge e = edges[eId];
                MutableNode u = nodes[e.ParentNodeId];
                MutableNode v = nodes[e.ChildNodeId];
                if (u.Kind != VascularTreeNodeKind.Bifurcation || v.Kind != VascularTreeNodeKind.Bifurcation)
                    continue;
                if (u.Id <= 1 || swapCount[u.Id] > 0 || swapCount[v.Id] > 0)
                    continue;

                float len = Vector3.Distance(effectivePos[u.Id], effectivePos[v.Id]);
                if (len >= CollapseThresholdMm)
                    continue;

                if (u.ParentEdgeId < 0 || u.ChildEdgeIds.Count != 2 || v.ChildEdgeIds.Count != 2)
                    continue;

                int otherUChildEdgeId = u.ChildEdgeIds[0] == e.Id ? u.ChildEdgeIds[1] : u.ChildEdgeIds[0];
                MutableEdge eSibU = edges[otherUChildEdgeId];
                MutableEdge eC1 = edges[v.ChildEdgeIds[0]];
                MutableEdge eC2 = edges[v.ChildEdgeIds[1]];

                Vector3 pParent = effectivePos[edges[u.ParentEdgeId].ParentNodeId];
                Vector3 pSib = effectivePos[eSibU.ChildNodeId];
                Vector3 pC1 = effectivePos[eC1.ChildNodeId];
                Vector3 pC2 = effectivePos[eC2.ChildNodeId];

                // Check if swapping eSibU with eC1 yields genuine positive separation force
                Vector3 dParent = Vector3.Normalize(pParent - effectivePos[u.Id]);
                Vector3 dSib = Vector3.Normalize(pSib - effectivePos[u.Id]);
                Vector3 dC1 = Vector3.Normalize(pC1 - effectivePos[v.Id]);
                Vector3 dC2 = Vector3.Normalize(pC2 - effectivePos[v.Id]);

                float currentPull = Vector3.Dot(dParent + dSib, dC1 + dC2);
                float swappedPull = Vector3.Dot(dParent + dC1, dSib + dC2);
                if (swappedPull < currentPull - 0.15f)
                {
                    // Swap eSibU and eC1
                    eSibU.ParentNodeId = v.Id;
                    eC1.ParentNodeId = u.Id;
                    u.ChildEdgeIds[u.ChildEdgeIds.IndexOf(eSibU.Id)] = eC1.Id;
                    v.ChildEdgeIds[v.ChildEdgeIds.IndexOf(eC1.Id)] = eSibU.Id;
                    e.FlowWeight = eSibU.FlowWeight + eC2.FlowWeight;
                    e.MurrayRadiusMm = ComputeMurrayRadius(e.FlowWeight, p, targets);
                    e.RequiredWallMm = EvaluateLocalWallThicknessMm(e.MurrayRadiusMm, targets);
                    e.MinBendRadiusMm = p.MinBendRadiusRatio * 2.0f * e.MurrayRadiusMm;
                    v.SubtreeFlow = e.FlowWeight;
                    swapCount[u.Id]++;
                    swapCount[v.Id]++;
                    _ = alpha;
                }
            }
        }

        private static float[] EstimateChordPathResistances(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            Vector3[] effectivePos,
            float[] edgeResistancePerMm,
            out float meanDp)
        {
            var dpByOutlet = new float[PathCount];
            var nodeDp = new float[nodes.Count];
            var stack = new Stack<int>();
            stack.Push(0);

            while (stack.Count > 0)
            {
                int nId = stack.Pop();
                MutableNode node = nodes[nId];
                if (node.Kind == VascularTreeNodeKind.OutletTerminal && node.OutletIndex >= 0)
                    dpByOutlet[node.OutletIndex] = nodeDp[nId];

                foreach (int ceId in node.ChildEdgeIds)
                {
                    MutableEdge ce = edges[ceId];
                    float len = MathF.Max(1.0f, Vector3.Distance(effectivePos[ce.ParentNodeId], effectivePos[ce.ChildNodeId]));
                    nodeDp[ce.ChildNodeId] = nodeDp[nId] + len * edgeResistancePerMm[ceId];
                    stack.Push(ce.ChildNodeId);
                }
            }

            float sum = 0f;
            for (int i = 0; i < PathCount; i++)
                sum += dpByOutlet[i];
            meanDp = MathF.Max(1e-9f, sum / PathCount);
            return dpByOutlet;
        }

        private static float ComputeSubtreeShortDeficit(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            int rootSubtreeNodeId,
            float[] outletDp,
            float meanDp)
        {
            float sum = 0f;
            float maxSub = 0f;
            int count = 0;
            var stack = new Stack<int>();
            stack.Push(rootSubtreeNodeId);
            while (stack.Count > 0)
            {
                int id = stack.Pop();
                MutableNode n = nodes[id];
                if (n.Kind == VascularTreeNodeKind.OutletTerminal && n.OutletIndex >= 0)
                {
                    float dp = outletDp[n.OutletIndex];
                    sum += dp;
                    if (dp > maxSub) maxSub = dp;
                    count++;
                }
                foreach (int ceId in n.ChildEdgeIds)
                    stack.Push(edges[ceId].ChildNodeId);
            }

            // Never pull a bifurcation upstream if any descendant is already a long/high-dp path
            if (count == 0 || maxSub >= 0.95f * meanDp) return 0f;
            float avgSub = sum / count;
            return Math.Clamp((meanDp - avgSub) / meanDp, 0f, 1f);
        }

        private static void RouteInitialEdgePolylines(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            GridCache grid,
            float splitAngleRad,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            var gScore = new float[GridTotalCells];
            var cameFrom = new int[GridTotalCells];
            var closed = new bool[GridTotalCells];
            var touched = new List<int>(4096);
            var heap = new BinaryMinHeap(2048);

            foreach (MutableEdge edge in edges)
            {
                MutableNode parent = nodes[edge.ParentNodeId];
                MutableNode child = nodes[edge.ChildNodeId];
                bool isTerminal = child.Kind == VascularTreeNodeKind.OutletTerminal;

                Vector3 startPt = parent.Position;
                Vector3 endPt = isTerminal
                    ? new Vector3(child.Position.X, child.Position.Y, sdf.ZLandMm)
                    : child.Position;

                List<Vector3> rawWaypoints;
                if (edge.Id == 0 || Vector3.Distance(startPt, endPt) < 10.0f)
                {
                    rawWaypoints = new List<Vector3> { startPt, endPt };
                }
                else
                {
                    float reqClear = edge.MurrayRadiusMm + edge.RequiredWallMm + 1.0f;
                    rawWaypoints = RunMultiRadiusAStar(
                        grid, startPt, endPt, reqClear, child.IsUpper, splitAngleRad,
                        p, gScore, cameFrom, closed, touched, heap);
                }

                if (isTerminal)
                {
                    // Append smooth 90-degree vertical landing arc from Z_land down to OutletKneeZMm (5.0)
                    Vector3 approachDir = rawWaypoints.Count >= 2
                        ? endPt - rawWaypoints[^2]
                        : endPt - startPt;
                    approachDir.Z = 0f;
                    Vector3 horizDir = approachDir.LengthSquared() > 1e-6f
                        ? Vector3.Normalize(approachDir)
                        : Vector3.Normalize(new Vector3(-endPt.Y * (child.IsUpper ? 1f : -1f), endPt.X * (child.IsUpper ? 1f : -1f), 0f));

                    float rLand = sdf.RLandMm;
                    Vector3 kneePos = child.Position; // (ox, oy, 5.0)
                    Vector3 arcCenter = new(kneePos.X - rLand * horizDir.X, kneePos.Y - rLand * horizDir.Y, kneePos.Z);
                    Vector3 arcStart = new(arcCenter.X, arcCenter.Y, kneePos.Z + rLand);

                    // Replace final straight approach near outlet with smooth arc entry
                    while (rawWaypoints.Count > 1 && Vector3.Distance(rawWaypoints[^1], kneePos) < rLand + 3.5f)
                        rawWaypoints.RemoveAt(rawWaypoints.Count - 1);

                    rawWaypoints.Add(arcStart);
                    const int ArcSteps = 4;
                    for (int a = 1; a <= ArcSteps; a++)
                    {
                        float ang = (0.5f * MathF.PI) * (a / (float)ArcSteps);
                        Vector3 arcPt = arcCenter + rLand * (MathF.Sin(ang) * horizDir + MathF.Cos(ang) * Vector3.UnitZ);
                        rawWaypoints.Add(arcPt);
                    }
                    rawWaypoints[^1] = kneePos;
                }

                float approxLen = ComputePolylineLength(rawWaypoints);
                int targetPts = Math.Clamp((int)MathF.Ceiling(approxLen / 3.5f) + 2, 6, 28);
                edge.Points = ResamplePolyline(rawWaypoints, targetPts);
                edge.Points[0] = parent.Position;
                edge.Points[^1] = child.Position;
                if (edge.Id == 0 && edge.Points.Count >= 3)
                {
                    edge.Points[1] = Vector3.Lerp(parent.Position, child.Position, 1.0f / (edge.Points.Count - 1));
                    edge.Points[1] = new Vector3(edge.Points[1].X, 0f, parent.Position.Z);
                }
                if (isTerminal && edge.Points.Count >= 3)
                {
                    float dz = MathF.Max(1.8f, Vector3.Distance(edge.Points[^1], edge.Points[^2]));
                    edge.Points[^2] = new Vector3(child.Position.X, child.Position.Y, child.Position.Z + MathF.Min(dz, 2.5f));
                }

                InitializeEdgeRadiiAndFades(edge, nodes, targets);
            }
        }

        private static List<Vector3> RunMultiRadiusAStar(
            GridCache grid,
            Vector3 startPt,
            Vector3 goalPt,
            float reqClearance,
            bool isUpper,
            float splitAngleRad,
            StatorCoolingRingParams p,
            float[] gScore,
            int[] cameFrom,
            bool[] closed,
            List<int> touched,
            BinaryMinHeap heap)
        {
            float[] phiGrid = grid.Phi;
            foreach (int idx in touched)
            {
                gScore[idx] = float.MaxValue;
                closed[idx] = false;
                cameFrom[idx] = -1;
            }
            touched.Clear();
            heap.Clear();

            // Lazy first-time init
            if (gScore[0] == 0f)
            {
                Array.Fill(gScore, float.MaxValue);
                Array.Fill(cameFrom, -1);
            }

            int startCell = WorldToGridIndex(startPt);
            int goalCell = WorldToGridIndex(goalPt);

            gScore[startCell] = 0f;
            cameFrom[startCell] = -1;
            touched.Add(startCell);
            heap.Push(startCell, Vector3.Distance(startPt, goalPt));

            int bestReachedCell = startCell;
            float bestGoalDist = Vector3.Distance(startPt, goalPt);
            int maxExpansions = 7000;
            int expansions = 0;

            while (heap.Count > 0 && expansions < maxExpansions)
            {
                int cur = heap.Pop();
                if (closed[cur]) continue;
                closed[cur] = true;
                expansions++;

                if (cur == goalCell)
                {
                    bestReachedCell = cur;
                    break;
                }

                DecodeGridIndex(cur, out int cx, out int cy, out int cz);
                Vector3 pCur = GridIndexToWorld(cx, cy, cz);
                float dToGoal = Vector3.Distance(pCur, goalPt);
                if (dToGoal < bestGoalDist)
                {
                    bestGoalDist = dToGoal;
                    bestReachedCell = cur;
                }

                float gCur = gScore[cur];

                for (int dz = -1; dz <= 1; dz++)
                {
                    int nz = cz + dz;
                    if (nz < 0 || nz >= GridNz) continue;
                    for (int dy = -1; dy <= 1; dy++)
                    {
                        int ny = cy + dy;
                        if (ny < 0 || ny >= GridNy) continue;
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            int nx = cx + dx;
                            if (nx < 0 || nx >= GridNx) continue;

                            int nxt = (nz * GridNy + ny) * GridNx + nx;
                            if (closed[nxt]) continue;

                            float phiNxt = phiGrid[nxt];
                            if (phiNxt < -2.0f) continue;

                            Vector3 pNxt = GridIndexToWorld(nx, ny, nz);
                            if (!IsOnSideWithMarginRad(grid.Theta[nxt], isUpper, splitAngleRad, marginRad: 0.22f) &&
                                Vector3.DistanceSquared(pNxt, startPt) > 10.0f * 10.0f)
                                continue;

                            float stepCost = EvaluateGridTransitionCost(
                                pCur, pNxt, nxt, grid, reqClearance, isUpper, splitAngleRad, p);
                            float ng = gCur + stepCost;
                            if (ng < gScore[nxt])
                            {
                                if (gScore[nxt] >= float.MaxValue * 0.5f)
                                    touched.Add(nxt);
                                gScore[nxt] = ng;
                                cameFrom[nxt] = cur;
                                float h = Vector3.Distance(pNxt, goalPt) * 1.02f;
                                heap.Push(nxt, ng + h);
                            }
                        }
                    }
                }
            }

            var reversed = new List<Vector3>(32);
            int trace = bestReachedCell;
            int guard = 0;
            while (trace >= 0 && guard++ < 512)
            {
                DecodeGridIndex(trace, out int gx, out int gy, out int gz);
                reversed.Add(GridIndexToWorld(gx, gy, gz));
                trace = cameFrom[trace];
            }
            reversed.Reverse();

            var waypoints = new List<Vector3>(reversed.Count + 2) { startPt };
            for (int i = 1; i < reversed.Count - 1; i++)
                waypoints.Add(reversed[i]);
            waypoints.Add(goalPt);

            // Light 1-pass Laplacian smoothing on interior A* grid waypoints to remove staircase steps
            for (int pass = 0; pass < 2; pass++)
            {
                for (int i = 1; i < waypoints.Count - 1; i++)
                    waypoints[i] = 0.25f * waypoints[i - 1] + 0.50f * waypoints[i] + 0.25f * waypoints[i + 1];
            }

            return waypoints;
        }

        private static void InitializeEdgeRadiiAndFades(
            MutableEdge edge,
            List<MutableNode> nodes,
            StatorCoolingRingTargets targets)
        {
            int n = edge.Points.Count;
            edge.Radii.Clear();
            edge.EndCircularFades.Clear();

            MutableNode parent = nodes[edge.ParentNodeId];
            MutableNode child = nodes[edge.ChildNodeId];
            bool isRootEdge = parent.Kind == VascularTreeNodeKind.InletRoot;
            bool isTerminalEdge = child.Kind == VascularTreeNodeKind.OutletTerminal;

            float rStart = isRootEdge ? targets.InletRadiusMm : edge.MurrayRadiusMm;
            float rEnd = isTerminalEdge ? targets.OutletRadiusMm : edge.MurrayRadiusMm;

            for (int k = 0; k < n; k++)
            {
                float u = n > 1 ? k / (float)(n - 1) : 0f;
                float r = edge.MurrayRadiusMm;
                if (isRootEdge)
                {
                    float tIn = SmoothStep(u / 0.85f);
                    r = rStart + tIn * (edge.MurrayRadiusMm - rStart);
                }
                if (isTerminalEdge && u > 0.72f)
                {
                    float tOut = SmoothStep((u - 0.72f) / 0.28f);
                    r += tOut * (rEnd - r);
                }

                float fade = 1.0f;
                if (isRootEdge)
                    fade *= SmoothStep(u / 0.65f);
                if (isTerminalEdge)
                    fade *= 1.0f - SmoothStep((u - 0.68f) / 0.30f);

                edge.Radii.Add(r);
                edge.EndCircularFades.Add(fade);
            }
        }

        // =====================================================================
        // Phase 3: Continuous 3D PBD Edge Relaxation + Final Gauss-Seidel Clamp
        // =====================================================================

        private static void RelaxTreeEdgesPbd(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float splitAngleRad,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            float targetYAngleRad = Math.Clamp(p.TargetBranchAngleDeg, 22.0f, 68.0f) * DegToRad;
            var edgeMin = new Vector3[edges.Count];
            var edgeMax = new Vector3[edges.Count];
            var edgeArcs = new float[edges.Count][];
            var edgeTotalLen = new float[edges.Count];

            // Precompute initial 1D resistance deficits for PathBalanceWeight bow impulse
            var outletDeficits = new float[PathCount];
            UpdatePathDeficitsFromTree(nodes, edges, p, outletDeficits);

            for (int iter = 0; iter < PbdTotalIterations; iter++)
            {
                bool isGaussSeidelClamp = iter >= PbdActiveIterations;
                float damp = isGaussSeidelClamp
                    ? 0.85f - 0.15f * ((iter - PbdActiveIterations) / (float)Math.Max(1, PbdGaussSeidelIterations - 1))
                    : 1.0f;

                if (!isGaussSeidelClamp && iter > 0 && iter % 12 == 0)
                    UpdatePathDeficitsFromTree(nodes, edges, p, outletDeficits);

                if (!isGaussSeidelClamp)
                {
                    // (a) PathBalanceWeight lateral/3D bow deflection ONLY on short terminal edges
                    if (p.PathBalanceWeight > 1e-4f)
                        ApplyPathBalanceBowImpulse(nodes, edges, outletDeficits, p, targets);

                    // (b) Edge tension + biharmonic fairing + continuous elevation potential
                    ApplyTensionAndElevation(nodes, edges, outletDeficits, splitAngleRad, p, sdf);

                    // (c) G1 tangent & Y-opening angle projection at every bifurcation
                    ApplyBifurcationAngleProjection(nodes, edges, targetYAngleRad, strength: 0.70f);
                }

                // Prevent vertex bunching (0.01 mm segments) without shortening or corner-cutting
                ApplyPbdSegmentLengthClamp(nodes, edges);

                // Update bounding boxes and arc lengths for (e) edge-edge distance checks
                UpdateEdgeBoundsAndArcs(edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen);

                // (e) Hard edge-vs-edge & arc-length-filtered self-collision projection
                int distPasses = isGaussSeidelClamp ? 3 : 1;
                for (int dPass = 0; dPass < distPasses; dPass++)
                {
                    if (dPass > 0) UpdateEdgeBoundsAndArcs(edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen);
                    ApplyPbdEdgeDistanceProjection(nodes, edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen, p, targets, damp);
                }

                // Keep segment spacing well-conditioned before curvature
                ApplyPbdSegmentLengthClamp(nodes, edges);

                // Clamp Y-opening angles strictly inside [22, 68] corridor (with gentle target bias) before curvature
                if (isGaussSeidelClamp)
                    ApplyBifurcationAngleProjection(nodes, edges, targetYAngleRad, strength: 0.20f, clampOnly: false);
                ApplyBifurcationAngleProjection(nodes, edges, targetYAngleRad, strength: 0.90f, clampOnly: true);

                // (d) Hard PBD curvature radius projection (R_c >= MinBendRadiusRatio * 2 * r_e)
                ApplyPbdCurvatureProjection(nodes, edges, p, 1.0f);

                // (f) Hard 3D teardrop-SDF projection along -grad with port corridor exceptions
                ApplyPbdSdfProjection(nodes, edges, p, targets, sdf, isGaussSeidelClamp ? 1.0f : 0.95f);

                // Final pass cleanup: run 3 Gauss-Seidel passes so distance, curvature, Y-angles, and SDF converge together
                if (iter == PbdTotalIterations - 1)
                {
                    for (int cPass = 0; cPass < 3; cPass++)
                    {
                        ApplyBifurcationAngleProjection(nodes, edges, targetYAngleRad, strength: 0.85f, clampOnly: true);
                        UpdateEdgeBoundsAndArcs(edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen);
                        ApplyPbdEdgeDistanceProjection(nodes, edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen, p, targets, 0.90f);
                        ApplyPbdSegmentLengthClamp(nodes, edges);
                        ApplyPbdCurvatureProjection(nodes, edges, p, 1.0f);
                        ApplyPbdSdfProjection(nodes, edges, p, targets, sdf, 1.0f);
                    }
                    for (int fPass = 0; fPass < 8; fPass++)
                    {
                        float fDamp = fPass < 5 ? 0.70f : 0.45f;
                        UpdateEdgeBoundsAndArcs(edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen);
                        ApplyPbdEdgeDistanceProjection(nodes, edges, edgeMin, edgeMax, edgeArcs, edgeTotalLen, p, targets, fDamp);
                        ApplyPbdSegmentLengthClamp(nodes, edges, preserveChildTangents: fPass >= 5);
                        ApplyPbdSdfProjection(nodes, edges, p, targets, sdf, 1.0f, 0.85f, moveBifurcationNodes: true);
                        ApplyBifurcationAngleProjection(nodes, edges, targetYAngleRad, strength: 0.95f, clampOnly: true, minClampDeg: 22.0f, maxClampDeg: 66.0f);
                        ApplyPbdCurvatureProjection(nodes, edges, p, fDamp, preserveChildTangents: true, allowRelaxStartPin: fPass < 5, customPasses: 6);
                    }
                    // Final SDF + micro-curvature settle (caps polish at 1.26*D so high MinBendRadiusRatio never pushes outside SDF bounds)
                    ApplyPbdSdfProjection(nodes, edges, p, targets, sdf, 1.0f, 0.35f, moveBifurcationNodes: true);
                    ApplyBifurcationAngleProjection(nodes, edges, targetYAngleRad, strength: 0.95f, clampOnly: true, minClampDeg: 22.0f, maxClampDeg: 66.5f);
                    float targetPolishRatio = MathF.Min(p.MinBendRadiusRatio * 1.15f, 1.26f);
                    ApplyPbdCurvatureProjection(nodes, edges, p, 0.75f, preserveChildTangents: true, allowRelaxStartPin: false, customPasses: 4, overrideMinRatio: targetPolishRatio);

                    // Keep coaxial inlet trunk edge=0 as a smooth tangent-matched Hermite curve (zero kinks)
                    if (edges.Count > 0 && edges[0].Points.Count >= 3)
                    {
                        MutableEdge e0 = edges[0];
                        Vector3 p0 = nodes[0].Position;
                        Vector3 p1 = nodes[1].Position;
                        p1.Y = Math.Clamp(p1.Y, -0.35f, 0.35f);
                        p1.Z = StatorCoolingRingConstants.DefaultInletZMm;
                        SyncNodePosition(nodes[1], p1, edges);
                        float chord = MathF.Max(2.0f, Vector3.Distance(p0, p1));
                        Vector3 tEnd = Vector3.Normalize(p1 - p0);
                        List<Vector3> smoothRoot = SampleCubicHermite(p0, p1, chord * Vector3.UnitX, chord * tEnd, e0.Points.Count);
                        for (int k = 0; k < e0.Points.Count; k++)
                            e0.Points[k] = smoothRoot[k];
                    }
                }

                // Periodic arc-length resampling ONLY during active relaxation (NEVER in final Gauss-Seidel clamp!)
                if (!isGaussSeidelClamp && iter > 0 && (iter + 1) % PbdResampleInterval == 0 && iter + 5 < PbdActiveIterations)
                {
                    for (int eId = 0; eId < edges.Count; eId++)
                    {
                        MutableEdge edge = edges[eId];
                        if (edge.Id == 0) continue;
                        bool isTerm = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                        ResampleEdgePreservingEnds(edge, isTerm);
                        InitializeEdgeRadiiAndFades(edge, nodes, targets);
                    }
                    EnforcePortBoundaryConstraints(nodes, edges);
                }
            }
        }

        private static void UpdatePathDeficitsFromTree(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingParams p,
            float[] outletDeficits)
        {
            ComputeTreeHydraulicsCore(nodes, edges, p, out _, out float[] outletDp);
            float sum = 0f;
            for (int i = 0; i < PathCount; i++)
                sum += outletDp[i];
            float mean = MathF.Max(1e-9f, sum / PathCount);

            for (int i = 0; i < PathCount; i++)
                outletDeficits[i] = Math.Clamp((mean - outletDp[i]) / mean, 0f, 1f);
        }

        private static void ApplyPathBalanceBowImpulse(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float[] outletDeficits,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            foreach (MutableEdge edge in edges)
            {
                MutableNode child = nodes[edge.ChildNodeId];
                if (child.Kind != VascularTreeNodeKind.OutletTerminal || child.OutletIndex < 0)
                    continue;

                float deficit = outletDeficits[child.OutletIndex];
                if (deficit <= 0.02f)
                    continue;

                int n = edge.Points.Count;
                if (n < 7) continue;

                Vector3 chord = edge.Points[^1] - edge.Points[0];
                Vector3 chordDir = chord.LengthSquared() > 1e-6f ? Vector3.Normalize(chord) : Vector3.UnitX;

                // Push perpendicular to chord upward (+Z) into free headroom and radially inward/outward
                float gain = 1.85f * p.PathBalanceWeight * deficit;
                for (int k = 2; k < n - 3; k++)
                {
                    float t = k / (float)(n - 1);
                    float env = MathF.Sin(MathF.PI * t);
                    Vector3 pt = edge.Points[k];
                    float rXY = MathF.Sqrt(pt.X * pt.X + pt.Y * pt.Y);
                    Vector3 radialXY = rXY > 1e-5f ? new Vector3(pt.X / rXY, pt.Y / rXY, 0f) : Vector3.UnitX;

                    float zHeadroom = MathF.Max(0f, (targets.MaxTotalHeightMm - 7.5f) - pt.Z);
                    float upWeight = MathF.Sqrt(Math.Clamp(zHeadroom / 14.0f, 0.05f, 1.0f));
                    Vector3 bowDir = new Vector3(-0.35f * radialXY.X, -0.35f * radialXY.Y, upWeight);
                    // Project orthogonal to chordDir
                    bowDir -= Vector3.Dot(bowDir, chordDir) * chordDir;
                    float len = bowDir.Length();
                    if (len > 1e-5f)
                    {
                        bowDir /= len;
                        edge.Points[k] = pt + gain * env * bowDir;
                    }
                }
            }
        }

        private static void ApplyTensionAndElevation(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float[] outletDeficits,
            float splitAngleRad,
            StatorCoolingRingParams p,
            StatorSdfContext sdf)
        {
            for (int eId = 0; eId < edges.Count; eId++)
            {
                MutableEdge edge = edges[eId];
                int n = edge.Points.Count;
                MutableNode child = nodes[edge.ChildNodeId];
                bool isTerm = child.Kind == VascularTreeNodeKind.OutletTerminal;
                bool isRootEdge = edge.Id == 0;
                int startK = isRootEdge ? 2 : 1;
                int endK = isTerm ? n - 2 : n - 1;

                float bowSuppression = 0f;
                if (isTerm && child.OutletIndex >= 0 && p.PathBalanceWeight > 1e-4f)
                    bowSuppression = Math.Clamp(0.80f * p.PathBalanceWeight * outletDeficits[child.OutletIndex], 0f, 0.85f);
                float tensWeight = 0.18f * (1.0f - bowSuppression);
                float elevWeight = 0.12f * (1.0f - bowSuppression);

                for (int k = startK; k < endK; k++)
                {
                    Vector3 pos = edge.Points[k];
                    Vector3 avg = 0.5f * (edge.Points[k - 1] + edge.Points[k + 1]);
                    Vector3 next = pos + tensWeight * (avg - pos);

                    // Continuous elevation + ObstacleOverpassBias potential
                    float u = k / (float)(n - 1);
                    float elevFade = isTerm ? 1.0f - SmoothStep((u - 0.58f) / 0.32f) : 1.0f;
                    if (isRootEdge) elevFade *= SmoothStep(u / 0.5f);

                    float zTarget = EvaluateContinuousElevationTarget(next, p, sdf);
                    next.Z += elevWeight * elevFade * (zTarget - next.Z);
                    // Gentle Z-spike regularization above nominal crown
                    float zSoftMax = MathF.Min(42.0f, zTarget + 9.0f);
                    if (next.Z > zSoftMax && !isRootEdge)
                        next.Z += 0.14f * (zSoftMax - next.Z);

                    // Lateral X shift for negative ObstacleOverpassBias near capsules
                    if (p.ObstacleOverpassBias < 0f)
                    {
                        float minObsDist = float.MaxValue;
                        for (int c = 0; c < sdf.RawCapsules.Length; c++)
                            minObsDist = MathF.Min(minObsDist, DistancePointToSegment(next, sdf.RawCapsules[c].Start, sdf.RawCapsules[c].End) - sdf.RawCapsules[c].RadiusMm);
                        if (minObsDist < 22.0f)
                        {
                            float wNear = 1.0f - Math.Clamp(minObsDist / 22.0f, 0f, 1f);
                            float sideSign = next.X >= 3.3f ? 1.0f : -1.0f;
                            next.X += 0.14f * wNear * (-p.ObstacleOverpassBias) * sideSign;
                        }
                    }

                    // Gentle watershed repulsion near splitAngleRad so UpperLowerSplitBias stays smoothly effective
                    float theta = MathF.Atan2(next.Y, next.X);
                    float rel = NormalizeAngleSignedRad(theta - splitAngleRad);
                    float absRel = MathF.Abs(rel);
                    if (absRel < 0.35f && next.X > -45.0f)
                    {
                        float pushSign = nodes[edge.ChildNodeId].IsUpper ? 1.0f : -1.0f;
                        float w = (0.35f - absRel) / 0.35f;
                        Vector3 tang = new(-MathF.Sin(theta), MathF.Cos(theta), 0f);
                        next += 0.25f * w * pushSign * tang;
                    }

                    edge.Points[k] = next;
                }
            }

            // Gently relax movable bifurcation vertices toward connected edge neighbors
            for (int nId = 1; nId < nodes.Count; nId++)
            {
                MutableNode node = nodes[nId];
                if (node.Kind != VascularTreeNodeKind.Bifurcation || node.ParentEdgeId < 0 || node.ChildEdgeIds.Count < 2)
                    continue;

                MutableEdge pe = edges[node.ParentEdgeId];
                MutableEdge c1 = edges[node.ChildEdgeIds[0]];
                MutableEdge c2 = edges[node.ChildEdgeIds[1]];

                Vector3 pNbr = pe.Points[^2];
                Vector3 c1Nbr = c1.Points[1];
                Vector3 c2Nbr = c2.Points[1];

                float wP = MathF.Pow(pe.FlowWeight, p.BranchingAlpha) / MathF.Max(2.0f, Vector3.Distance(node.Position, pNbr));
                float w1 = MathF.Pow(c1.FlowWeight, p.BranchingAlpha) / MathF.Max(2.0f, Vector3.Distance(node.Position, c1Nbr));
                float w2 = MathF.Pow(c2.FlowWeight, p.BranchingAlpha) / MathF.Max(2.0f, Vector3.Distance(node.Position, c2Nbr));
                Vector3 weiszfeldTarget = (wP * pNbr + w1 * c1Nbr + w2 * c2Nbr) / (wP + w1 + w2);

                float stepScale = node.Id == 1 ? 0.12f : 0.22f;
                Vector3 moved = Vector3.Lerp(node.Position, weiszfeldTarget, stepScale);
                if (node.Id == 1)
                {
                    moved.X = Math.Clamp(moved.X, -83.2f, -77.5f);
                    moved.Y = Math.Clamp(moved.Y, -0.35f, 0.35f);
                    moved.Z = StatorCoolingRingConstants.DefaultInletZMm;
                }
                SyncNodePosition(node, moved, edges);
            }
        }

        private static void ApplyBifurcationAngleProjection(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float targetYAngleRad,
            float strength,
            bool clampOnly = false,
            float minClampDeg = 22.0f,
            float maxClampDeg = 63.0f)
        {
            float minAngleRad = minClampDeg * DegToRad;
            float maxAngleRad = maxClampDeg * DegToRad;

            for (int nId = 1; nId < nodes.Count; nId++)
            {
                MutableNode node = nodes[nId];
                if (node.Kind != VascularTreeNodeKind.Bifurcation || node.ParentEdgeId < 0 || node.ChildEdgeIds.Count < 2)
                    continue;

                MutableEdge pe = edges[node.ParentEdgeId];
                MutableEdge c1 = edges[node.ChildEdgeIds[0]];
                MutableEdge c2 = edges[node.ChildEdgeIds[1]];

                Vector3 v = node.Position;
                Vector3 pPrev = pe.Points[^2];
                Vector3 p1 = c1.Points[1];
                Vector3 p2 = c2.Points[1];

                float lp = MathF.Max(1.0f, Vector3.Distance(v, pPrev));
                float l1 = MathF.Max(1.0f, Vector3.Distance(v, p1));
                float l2 = MathF.Max(1.0f, Vector3.Distance(v, p2));

                Vector3 tIn = (v - pPrev) / lp;
                Vector3 t1 = (p1 - v) / l1;
                Vector3 t2 = (p2 - v) / l2;

                float cDir = Vector3.Dot(t1, t2);
                float currentAngle = MathF.Acos(Math.Clamp(cDir, -1f, 1f));
                float desiredAngle = targetYAngleRad;
                if (clampOnly)
                {
                    if (currentAngle >= minAngleRad && currentAngle <= maxAngleRad)
                        continue;
                    desiredAngle = Math.Clamp(currentAngle, minAngleRad, maxAngleRad);
                }

                Vector3 bisector = t1 + t2;
                if (bisector.LengthSquared() < 1e-6f)
                    bisector = tIn;
                else
                    bisector = Vector3.Normalize(bisector);

                // Ensure smooth G1 alignment with incoming parent tangent (no 90-degree sudden turns)
                Vector3 bAligned = clampOnly ? bisector : Vector3.Normalize(Vector3.Lerp(bisector, tIn, 0.55f));
                Vector3 diff = t1 - t2;
                Vector3 sDir = diff - Vector3.Dot(diff, bAligned) * bAligned;
                if (sDir.LengthSquared() < 1e-6f)
                {
                    sDir = Vector3.Cross(bAligned, Vector3.UnitZ);
                    if (sDir.LengthSquared() < 1e-6f) sDir = Vector3.UnitY;
                }
                sDir = Vector3.Normalize(sDir);

                float half = 0.5f * desiredAngle;
                Vector3 t1Goal = MathF.Cos(half) * bAligned + MathF.Sin(half) * sDir;
                Vector3 t2Goal = MathF.Cos(half) * bAligned - MathF.Sin(half) * sDir;

                bool c1TermPin = nodes[c1.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal && c1.Points.Count <= 3;
                bool c2TermPin = nodes[c2.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal && c2.Points.Count <= 3;
                if (!c1TermPin) c1.Points[1] = Vector3.Lerp(p1, v + l1 * t1Goal, strength);
                if (!c2TermPin) c2.Points[1] = Vector3.Lerp(p2, v + l2 * t2Goal, strength);

                if (!clampOnly && pe.Points.Count > 2)
                {
                    Vector3 pPrevGoal = v - lp * bAligned;
                    pe.Points[^2] = Vector3.Lerp(pPrev, pPrevGoal, 0.35f * strength);
                }

                node.Tangent = bAligned;
            }
        }

        private static void ApplyPbdEdgeDistanceProjection(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            Vector3[] edgeMin,
            Vector3[] edgeMax,
            float[][] edgeArcs,
            float[] edgeTotalLen,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            float damp)
        {
            const float MinWallGap = 2.4f;
            int edgeCount = edges.Count;

            for (int i = 0; i < edgeCount; i++)
            {
                MutableEdge ea = edges[i];
                int na = ea.Points.Count;
                float minBendArcThresh = MathF.PI * MathF.Max(ea.MinBendRadiusMm, ea.MurrayRadiusMm + ea.RequiredWallMm) + 2.0f;

                // 1. Same-edge arc-length-filtered self-collision
                for (int sa = 0; sa < na - 1; sa++)
                {
                    float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                    float ra = 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]);
                    float fadeA = 0.5f * (ea.EndCircularFades[sa] + ea.EndCircularFades[sa + 1]);
                    float wallA = EvaluateLocalWallThicknessMm(ra, targets);

                    for (int sb = sa + 2; sb < na - 1; sb++)
                    {
                        float arcB = 0.5f * (edgeArcs[i][sb] + edgeArcs[i][sb + 1]);
                        if (arcB - arcA <= minBendArcThresh)
                            continue;

                        float d = SegmentToSegmentDistance(ea.Points[sa], ea.Points[sa + 1], ea.Points[sb], ea.Points[sb + 1], out float ta, out float tb);
                        Vector3 qa = Vector3.Lerp(ea.Points[sa], ea.Points[sa + 1], ta);
                        Vector3 qb = Vector3.Lerp(ea.Points[sb], ea.Points[sb + 1], tb);
                        Vector3 diff = qa - qb;
                        Vector3 dir = d > 1e-5f ? diff / d : Vector3.UnitZ;

                        float rb = 0.5f * (ea.Radii[sb] + ea.Radii[sb + 1]);
                        float fadeB = 0.5f * (ea.EndCircularFades[sb] + ea.EndCircularFades[sb + 1]);
                        float wallB = EvaluateLocalWallThicknessMm(rb, targets);

                        Vector3 tanA = EstimateTangent(ea.Points, sa);
                        Vector3 tanB = EstimateTangent(ea.Points, sb);
                        float envA = EvaluateTeardropCrossSectionRadius(ra, p.CrossSectionAspect, -dir, tanA, fadeA) + wallA;
                        float envB = EvaluateTeardropCrossSectionRadius(rb, p.CrossSectionAspect, dir, tanB, fadeB) + wallB;
                        float reqSep = envA + envB + MinWallGap;

                        if (d < reqSep)
                        {
                            Vector3 push = 0.5f * damp * (reqSep - d) * dir;
                            PushSegmentPoints(ea, sa, ta, push, nodes, edges);
                            PushSegmentPoints(ea, sb, tb, -push, nodes, edges);
                        }
                    }
                }

                // 2. Pairwise edge-vs-edge
                float maxPadA = ea.MurrayRadiusMm * 1.5f + ea.RequiredWallMm + MinWallGap + 6.0f;
                for (int j = i + 1; j < edgeCount; j++)
                {
                    MutableEdge eb = edges[j];
                    float maxPadB = eb.MurrayRadiusMm * 1.5f + eb.RequiredWallMm + MinWallGap;
                    float pad = maxPadA + maxPadB;

                    if (edgeMax[i].X + pad < edgeMin[j].X || edgeMin[i].X - pad > edgeMax[j].X ||
                        edgeMax[i].Y + pad < edgeMin[j].Y || edgeMin[i].Y - pad > edgeMax[j].Y ||
                        edgeMax[i].Z + pad < edgeMin[j].Z || edgeMin[i].Z - pad > edgeMax[j].Z)
                        continue;

                    bool shareParent = ea.ParentNodeId == eb.ParentNodeId;
                    bool shareChild = ea.ChildNodeId == eb.ChildNodeId;
                    bool parentChildAB = ea.ChildNodeId == eb.ParentNodeId;
                    bool parentChildBA = eb.ChildNodeId == ea.ParentNodeId;

                    float crotchLen = 0f;
                    if (shareParent)
                    {
                        Vector3 tA = EstimateInitialEdgeDirection(ea.Points);
                        Vector3 tB = EstimateInitialEdgeDirection(eb.Points);
                        float actualDeg = MathF.Acos(Math.Clamp(Vector3.Dot(tA, tB), -1f, 1f)) * RadToDeg;
                        float effDeg = MathF.Max(20.0f, MathF.Min(Math.Clamp(p.TargetBranchAngleDeg, 22f, 68f), actualDeg));
                        crotchLen = (ea.MurrayRadiusMm + ea.RequiredWallMm + eb.MurrayRadiusMm + eb.RequiredWallMm + 2.5f) /
                                    MathF.Max(0.25f, 2.0f * MathF.Sin(0.5f * effDeg * DegToRad));
                    }

                    int nb = eb.Points.Count;
                    for (int sa = 0; sa < na - 1; sa++)
                    {
                        float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                        float distFromParentA = arcA;
                        float distFromChildA = edgeTotalLen[i] - arcA;
                        float ra = 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]);
                        float fadeA = 0.5f * (ea.EndCircularFades[sa] + ea.EndCircularFades[sa + 1]);
                        float wallA = EvaluateLocalWallThicknessMm(ra, targets);
                        Vector3 tanA = EstimateTangent(ea.Points, sa);

                        for (int sb = 0; sb < nb - 1; sb++)
                        {
                            float arcB = 0.5f * (edgeArcs[j][sb] + edgeArcs[j][sb + 1]);
                            float distFromParentB = arcB;
                            float distFromChildB = edgeTotalLen[j] - arcB;

                            float crotchWeight = 1.0f;
                            float reqSepScale = 1.0f;
                            if (shareParent)
                            {
                                float dMax = MathF.Max(distFromParentA, distFromParentB);
                                if (dMax <= crotchLen * 0.55f) continue;
                                if (dMax < crotchLen * 0.98f)
                                {
                                    float ramp = SmoothStep((dMax - crotchLen * 0.72f) / (0.26f * crotchLen));
                                    crotchWeight = 0.6f + 0.4f * ramp;
                                    reqSepScale = ramp;
                                }
                            }
                            if (shareChild && MathF.Max(distFromChildA, distFromChildB) <= 10.0f)
                                continue;
                            if (parentChildAB && distFromChildA + distFromParentB <= MathF.PI * MathF.Max(ea.MurrayRadiusMm + ea.RequiredWallMm, 5.0f))
                                continue;
                            if (parentChildBA && distFromParentA + distFromChildB <= MathF.PI * MathF.Max(eb.MurrayRadiusMm + eb.RequiredWallMm, 5.0f))
                                continue;

                            Vector3 a0 = ea.Points[sa], a1 = ea.Points[sa + 1];
                            Vector3 b0 = eb.Points[sb], b1 = eb.Points[sb + 1];
                            float cullDist = 0.5f * (Vector3.Distance(a0, a1) + Vector3.Distance(b0, b1)) + pad;
                            if (Vector3.DistanceSquared(0.5f * (a0 + a1), 0.5f * (b0 + b1)) > cullDist * cullDist)
                                continue;

                            float d = SegmentToSegmentDistance(a0, a1, b0, b1, out float ta, out float tb);
                            if (d >= pad) continue;

                            Vector3 qa = Vector3.Lerp(ea.Points[sa], ea.Points[sa + 1], ta);
                            Vector3 qb = Vector3.Lerp(eb.Points[sb], eb.Points[sb + 1], tb);
                            Vector3 diff = qa - qb;
                            Vector3 dir = d > 1e-5f ? diff / d : Vector3.UnitZ;

                            float rb = 0.5f * (eb.Radii[sb] + eb.Radii[sb + 1]);
                            float fadeB = 0.5f * (eb.EndCircularFades[sb] + eb.EndCircularFades[sb + 1]);
                            float wallB = EvaluateLocalWallThicknessMm(rb, targets);
                            Vector3 tanB = EstimateTangent(eb.Points, sb);

                            float envA = EvaluateTeardropCrossSectionRadius(ra, p.CrossSectionAspect, -dir, tanA, fadeA) + wallA;
                            float envB = EvaluateTeardropCrossSectionRadius(rb, p.CrossSectionAspect, dir, tanB, fadeB) + wallB;
                            float minFluidSep = ra + rb + 0.35f;
                            float fullSep = envA + envB + MinWallGap;
                            float reqSep = shareParent ? minFluidSep + reqSepScale * (fullSep - minFluidSep) : fullSep;

                            if (d < reqSep)
                            {
                                // Weight split favors pushing thinner branch more than thick trunk, and transfers 100% if one segment is pinned
                                bool movA = IsSegmentMovable(ea, sa, nodes);
                                bool movB = IsSegmentMovable(eb, sb, nodes);
                                float mobA = movA ? 1.0f / MathF.Max(1.0f, ea.FlowWeight) : 0f;
                                float mobB = movB ? 1.0f / MathF.Max(1.0f, eb.FlowWeight) : 0f;
                                float mobSum = mobA + mobB;
                                if (mobSum > 1e-6f)
                                {
                                    float corr = damp * crotchWeight * (reqSep - d);
                                    if (mobA > 0f) PushSegmentPoints(ea, sa, ta, (corr * (mobA / mobSum)) * dir, nodes, edges);
                                    if (mobB > 0f) PushSegmentPoints(eb, sb, tb, -(corr * (mobB / mobSum)) * dir, nodes, edges);
                                }
                            }
                        }
                    }
                }
            }
        }

        private static bool IsSegmentMovable(MutableEdge edge, int segIdx, List<MutableNode> nodes)
        {
            int n = edge.Points.Count;
            bool isChildTerm = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
            bool startIsInternalBif = segIdx == 0 && nodes[edge.ParentNodeId].Kind == VascularTreeNodeKind.Bifurcation && edge.ParentNodeId > 1;
            bool endIsInternalBif = segIdx + 1 == n - 1 && nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.Bifurcation && edge.ChildNodeId > 1;
            bool startMovable = (segIdx > 0 || startIsInternalBif) && !(edge.Id == 0 && segIdx == 1) && !(isChildTerm && segIdx >= n - 2);
            bool endMovable = (segIdx + 1 < n - 1 || endIsInternalBif) && !(edge.Id == 0 && segIdx + 1 == 1) && !(isChildTerm && segIdx + 1 >= n - 2);
            return startMovable || endMovable;
        }

        private static void PushSegmentPoints(
            MutableEdge edge,
            int segIdx,
            float t,
            Vector3 delta,
            List<MutableNode> nodes,
            List<MutableEdge> edges)
        {
            int n = edge.Points.Count;
            bool isChildTerm = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
            bool startIsInternalBif = segIdx == 0 && nodes[edge.ParentNodeId].Kind == VascularTreeNodeKind.Bifurcation && edge.ParentNodeId > 1;
            bool endIsInternalBif = segIdx + 1 == n - 1 && nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.Bifurcation && edge.ChildNodeId > 1;
            bool startMovable = (segIdx > 0 || startIsInternalBif) && !(edge.Id == 0 && segIdx == 1) && !(isChildTerm && segIdx >= n - 2);
            bool endMovable = (segIdx + 1 < n - 1 || endIsInternalBif) && !(edge.Id == 0 && segIdx + 1 == 1) && !(isChildTerm && segIdx + 1 >= n - 2);

            if (startMovable && endMovable)
            {
                if (startIsInternalBif) SyncNodePosition(nodes[edge.ParentNodeId], nodes[edge.ParentNodeId].Position + (1.0f - t) * delta, edges);
                else edge.Points[segIdx] += (1.0f - t) * delta;

                if (endIsInternalBif) SyncNodePosition(nodes[edge.ChildNodeId], nodes[edge.ChildNodeId].Position + t * delta, edges);
                else edge.Points[segIdx + 1] += t * delta;
            }
            else if (startMovable)
            {
                if (startIsInternalBif) SyncNodePosition(nodes[edge.ParentNodeId], nodes[edge.ParentNodeId].Position + delta, edges);
                else edge.Points[segIdx] += delta;
            }
            else if (endMovable)
            {
                if (endIsInternalBif) SyncNodePosition(nodes[edge.ChildNodeId], nodes[edge.ChildNodeId].Position + delta, edges);
                else edge.Points[segIdx + 1] += delta;
            }
        }

        private static void ApplyPbdSegmentLengthClamp(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            bool preserveChildTangents = false)
        {
            foreach (MutableEdge edge in edges)
            {
                int n = edge.Points.Count;
                if (n < 3) continue;

                bool isTerm = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                bool pinStartTan = preserveChildTangents && nodes[edge.ParentNodeId].Kind == VascularTreeNodeKind.Bifurcation && n >= 4;
                float totalLen = ComputePolylineLength(edge.Points);
                float avgSeg = MathF.Max(1.0f, totalLen / (n - 1));
                float minSeg = MathF.Max(0.85f, 0.60f * avgSeg);
                float maxSeg = MathF.Max(minSeg * 1.45f, 1.70f * avgSeg);

                for (int pass = 0; pass < 3; pass++)
                {
                    for (int k = 0; k < n - 1; k++)
                    {
                        bool canMoveA = k > 0 && !(edge.Id == 0 && k == 1) && !(isTerm && k == n - 2) && !(pinStartTan && k == 1);
                        bool canMoveB = k + 1 < n - 1 && !(edge.Id == 0 && k + 1 == 1) && !(isTerm && k + 1 == n - 2) && !(pinStartTan && k + 1 == 1);
                        if (!canMoveA && !canMoveB) continue;

                        Vector3 a = edge.Points[k];
                        Vector3 b = edge.Points[k + 1];
                        Vector3 diff = b - a;
                        float d = diff.Length();
                        if (d >= minSeg && d <= maxSeg) continue;

                        float target = d < minSeg ? minSeg : maxSeg;
                        Vector3 dir = d > 1e-5f ? diff / d : Vector3.Normalize(edge.Points[^1] - edge.Points[0]);
                        float corr = d - target;

                        if (canMoveA && canMoveB)
                        {
                            edge.Points[k] = a + 0.5f * corr * dir;
                            edge.Points[k + 1] = b - 0.5f * corr * dir;
                        }
                        else if (canMoveA)
                        {
                            edge.Points[k] = a + corr * dir;
                        }
                        else
                        {
                            edge.Points[k + 1] = b - corr * dir;
                        }
                    }
                }
            }
        }

        private static void ApplyPbdCurvatureProjection(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingParams p,
            float damp,
            bool preserveChildTangents = false,
            bool allowRelaxStartPin = false,
            int customPasses = 0,
            float overrideMinRatio = 0f)
        {
            foreach (MutableEdge edge in edges)
            {
                int n = edge.Points.Count;
                bool isTerm = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                bool isParentBif = nodes[edge.ParentNodeId].Kind == VascularTreeNodeKind.Bifurcation;
                float effRatio = overrideMinRatio > 0f ? overrideMinRatio : p.MinBendRadiusRatio * (preserveChildTangents ? 1.18f : 1.14f);
                float minRc = effRatio * 2.0f * MathF.Max(0.5f, edge.MurrayRadiusMm);

                int passes = customPasses > 0 ? customPasses : (preserveChildTangents ? 13 : 4);
                for (int pass = 0; pass < passes; pass++)
                {
                    bool forward = (pass & 1) == 0;
                    for (int step = 1; step < n - 1; step++)
                    {
                        int k = forward ? step : (n - 1 - step);
                        Vector3 a = edge.Points[k - 1];
                        Vector3 b = edge.Points[k];
                        Vector3 c = edge.Points[k + 1];

                        Vector3 u = b - a;
                        Vector3 v = c - b;
                        Vector3 w = c - a;
                        float lu = u.Length();
                        float lv = v.Length();
                        float lw = w.Length();
                        if (lu < 1e-4f || lv < 1e-4f || lw < 1e-4f)
                            continue;

                        float crossLen = Vector3.Cross(u, v).Length();
                        if (crossLen < 1e-6f)
                            continue;

                        float rc = (lu * lv * lw) / (2.0f * crossLen);
                        if (rc >= minRc)
                            continue;

                        Vector3 wUnit = w / lw;
                        Vector3 perp = (b - a) - Vector3.Dot(b - a, wUnit) * wUnit;
                        float h = perp.Length();
                        if (h < 1e-5f) continue;

                        Vector3 hDir = perp / h;
                        float hMax = 0.5f * lw < minRc
                            ? minRc - MathF.Sqrt(MathF.Max(0f, minRc * minRc - 0.25f * lw * lw))
                            : (lu * lv) / (2.0f * minRc);
                        hMax = MathF.Min(hMax, (lu * lv) / (2.0f * minRc));
                        float dh = MathF.Max(0f, h - hMax);
                        if (dh <= 1e-5f) continue;

                        bool pinStartTan = preserveChildTangents && isParentBif && n >= 4 &&
                            (!allowRelaxStartPin || rc >= p.MinBendRadiusRatio * 2.0f * MathF.Max(0.5f, edge.MurrayRadiusMm) * 1.05f);
                        bool canMoveA = k - 1 > 0 && !(edge.Id == 0 && k - 1 == 1) && !(isTerm && k - 1 == n - 2) && !(pinStartTan && k - 1 == 1);
                        bool canMoveB = !(edge.Id == 0 && k == 1) && !(isTerm && k == n - 2) && !(pinStartTan && k == 1);
                        bool canMoveC = k + 1 < n - 1 && !(isTerm && k + 1 == n - 2) && !(pinStartTan && k + 1 == 1);

                        Vector3 corr = damp * dh * hDir;
                        if (canMoveB && canMoveA && canMoveC)
                        {
                            edge.Points[k] -= 0.70f * corr;
                            edge.Points[k - 1] += 0.15f * corr;
                            edge.Points[k + 1] += 0.15f * corr;
                        }
                        else if (canMoveB)
                        {
                            edge.Points[k] -= (canMoveA || canMoveC ? 0.80f : 1.00f) * corr;
                            if (canMoveA) edge.Points[k - 1] += 0.20f * corr;
                            if (canMoveC) edge.Points[k + 1] += 0.20f * corr;
                        }
                        else if (canMoveA && canMoveC)
                        {
                            edge.Points[k - 1] += 0.50f * corr;
                            edge.Points[k + 1] += 0.50f * corr;
                        }
                        else if (canMoveA)
                        {
                            float scale = MathF.Min(0.80f, 0.65f * lw / MathF.Max(1e-3f, lv));
                            edge.Points[k - 1] += scale * corr;
                        }
                        else if (canMoveC)
                        {
                            float scale = MathF.Min(0.80f, 0.65f * lw / MathF.Max(1e-3f, lu));
                            Vector3 movedC = edge.Points[k + 1] + scale * corr;
                            // Maintain minimum segment length from P[k] so endpoint curvature projection cannot bunch points
                            Vector3 segDir = movedC - b;
                            float segLen = segDir.Length();
                            if (segLen < MathF.Max(1.2f, 0.55f * lu) && segLen > 1e-5f)
                                movedC = b + (segDir / segLen) * MathF.Max(1.2f, 0.55f * lu);
                            edge.Points[k + 1] = movedC;
                        }
                    }
                }
            }
        }

        private static void ApplyPbdSdfProjection(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf,
            float damp,
            float boundaryMargin = 0.95f,
            bool moveBifurcationNodes = true,
            bool clampWallsOnly = false)
        {
            float BoundaryMargin = boundaryMargin;

            for (int pass = 0; pass < 2; pass++)
            {
                foreach (MutableEdge edge in edges)
                {
                    int n = edge.Points.Count;
                    bool isTerm = nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                    bool pinStartTan = !moveBifurcationNodes && nodes[edge.ParentNodeId].Kind == VascularTreeNodeKind.Bifurcation && n >= 4;
                    int startK = (edge.Id == 0 || pinStartTan) ? 2 : 1;
                    int endK = isTerm ? n - 2 : n - 1;

                    for (int k = startK; k < endK; k++)
                    {
                        Vector3 pos = edge.Points[k];
                        float rFluid = edge.Radii[k];
                        float wall = EvaluateLocalWallThicknessMm(rFluid, targets);
                        float fade = edge.EndCircularFades[k];
                        Vector3 tan = EstimateTangent(edge.Points, k);

                        pos = ProjectSinglePointAgainstSdfs(pos, tan, rFluid, wall, fade, p, targets, sdf, BoundaryMargin, damp, clampWallsOnly);
                        edge.Points[k] = pos;
                    }
                }

                // Also project movable bifurcation nodes against SDFs
                if (moveBifurcationNodes)
                {
                    for (int nId = 2; nId < nodes.Count; nId++)
                    {
                        MutableNode node = nodes[nId];
                        if (node.Kind != VascularTreeNodeKind.Bifurcation || node.ParentEdgeId < 0)
                            continue;

                        MutableEdge pe = edges[node.ParentEdgeId];
                        float rFluid = pe.MurrayRadiusMm;
                        float wall = pe.RequiredWallMm;
                        Vector3 pos = ProjectSinglePointAgainstSdfs(
                            node.Position, pe.Points.Count >= 2 ? EstimateTangent(pe.Points, pe.Points.Count - 1) : Vector3.UnitX,
                            rFluid, wall, 1.0f, p, targets, sdf, BoundaryMargin + 0.35f, damp);
                        float minBifZ = MathF.Min(sdf.ZLandMm + 4.5f, targets.MaxTotalHeightMm - rFluid - wall - 2.0f);
                        if (pos.Z < minBifZ) pos.Z = minBifZ;
                        SyncNodePosition(node, pos, edges);
                    }
                }
            }
        }

        private static Vector3 ProjectSinglePointAgainstSdfs(
            Vector3 pos,
            Vector3 tan,
            float rFluid,
            float wall,
            float fade,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf,
            float margin,
            float damp,
            bool clampWallsOnly = false)
        {
            // 1. Radial KeepIn (R >= 46, R <= 94 with inlet corridor exemption; extra inner margin compensates SolidBuilder voxOverOffset+voxSmoothen)
            float dRad = sdf.RadialKeepIn.EvaluateDistanceAndGradient(pos, out Vector3 gradRad);
            float envRad = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -gradRad, tan, fade) + wall;
            bool isInnerWall = gradRad.X * pos.X + gradRad.Y * pos.Y > 0f;
            float radMargin = isInnerWall ? MathF.Max(margin, 1.25f) : margin;
            if (dRad < envRad + radMargin)
                pos += damp * ((envRad + radMargin) - dRad) * gradRad;

            // 2. Axial KeepIn (Z >= 6 with outlet funnel exemption, Z <= 54)
            float dAx = sdf.AxialKeepIn.EvaluateDistanceAndGradient(pos, out Vector3 gradAx);
            float envAx = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -gradAx, tan, fade) + wall;
            if (dAx < envAx + margin)
                pos += damp * ((envAx + margin) - dAx) * gradAx;

            if (!clampWallsOnly)
            {
                float obsMargin = MathF.Min(margin, 0.70f);

                // 3. 4x M5 Bolt keep-out columns
                for (int b = 0; b < sdf.BoltObstacles.Length; b++)
                {
                    float dBolt = sdf.BoltObstacles[b].EvaluateDistanceAndGradient(pos, out Vector3 gradBolt);
                    float envBolt = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -gradBolt, tan, fade) + wall;
                    float reqBolt = envBolt + targets.MinRequiredBoltClearanceMm + obsMargin;
                    if (dBolt < reqBolt)
                        pos += damp * (reqBolt - dBolt) * gradBolt;
                }

                // 4. 4x HV/Sensor capsule obstacles
                for (int c = 0; c < sdf.CapsuleObstacles.Length; c++)
                {
                    float dCap = sdf.CapsuleObstacles[c].EvaluateDistanceAndGradient(pos, out Vector3 gradCap);
                    float envCap = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -gradCap, tan, fade) + wall;
                    float reqCap = envCap + targets.MinRequiredObstacleClearanceMm + obsMargin;
                    if (dCap < reqCap)
                        pos += damp * (reqCap - dCap) * gradCap;
                }
            }

            // 5. SW-24 hex clearance plane
            float hexMargin = clampWallsOnly ? margin : 1.1f;
            float dHex = sdf.Sw24Obstacle.EvaluateDistanceAndGradient(pos, out Vector3 gradHex);
            float envHex = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -gradHex, tan, fade) + wall;
            float reqHex = envHex + targets.MinRequiredObstacleClearanceMm + hexMargin;
            if (dHex < reqHex)
                pos += damp * (reqHex - dHex) * gradHex;

            return pos;
        }

        private static void EnforcePortBoundaryConstraints(
            List<MutableNode> nodes,
            List<MutableEdge> edges)
        {
            MutableNode root = nodes[0];
            Vector3 rootPos = new(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, StatorCoolingRingConstants.DefaultInletZMm);
            SyncNodePosition(root, rootPos, edges);
            if (edges.Count > 0 && edges[0].Points.Count >= 3)
            {
                Vector3 p1 = edges[0].Points[1];
                edges[0].Points[1] = new Vector3(Math.Clamp(p1.X, rootPos.X + 2.0f, nodes[1].Position.X - 2.0f), 0f, rootPos.Z);
            }

            foreach (MutableEdge edge in edges)
            {
                MutableNode child = nodes[edge.ChildNodeId];
                if (child.Kind == VascularTreeNodeKind.OutletTerminal && edge.Points.Count >= 3)
                {
                    edge.Points[^1] = child.Position;
                    float z2 = Math.Clamp(edge.Points[^2].Z, child.Position.Z + 1.5f, child.Position.Z + 3.0f);
                    edge.Points[^2] = new Vector3(child.Position.X, child.Position.Y, z2);
                }
            }
        }

        private static void SyncNodePosition(MutableNode node, Vector3 pos, List<MutableEdge> edges)
        {
            node.Position = pos;
            if (node.ParentEdgeId >= 0)
                edges[node.ParentEdgeId].Points[^1] = pos;
            foreach (int ceId in node.ChildEdgeIds)
                edges[ceId].Points[0] = pos;
        }

        private static void AddOptionalFarSideBridgeEdge(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            int upperBoundaryIdx,
            int lowerBoundaryIdx,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            MutableEdge? upperTerm = null;
            MutableEdge? lowerTerm = null;
            foreach (MutableEdge e in edges)
            {
                MutableNode c = nodes[e.ChildNodeId];
                if (c.Kind == VascularTreeNodeKind.OutletTerminal)
                {
                    if (c.OutletIndex == upperBoundaryIdx) upperTerm = e;
                    else if (c.OutletIndex == lowerBoundaryIdx) lowerTerm = e;
                }
            }
            if (upperTerm == null || lowerTerm == null) return;

            int idxU = Math.Max(1, upperTerm.Points.Count - 4);
            int idxL = Math.Max(1, lowerTerm.Points.Count - 4);
            Vector3 pU = upperTerm.Points[idxU];
            Vector3 pL = lowerTerm.Points[idxL];
            Vector3 mid = 0.5f * (pU + pL);
            float rMinBridge = MathF.Max(targets.MinInnerRadiusMm + 12.0f, targets.PitchCircleRadiusMm - 2.0f);
            float rMid = MathF.Sqrt(mid.X * mid.X + mid.Y * mid.Y);
            if (rMid < rMinBridge && rMid > 1e-4f)
                mid = new Vector3(mid.X * (rMinBridge / rMid), mid.Y * (rMinBridge / rMid), mid.Z);

            var pts = ResamplePolyline(new List<Vector3> { pU, mid, pL }, 9);
            float rBridge = MathF.Max(targets.MinBranchRadiusMm + 0.25f, targets.OutletRadiusMm * 0.90f);
            var bridgeEdge = new MutableEdge
            {
                Id = edges.Count,
                ParentNodeId = upperTerm.ParentNodeId,
                ChildNodeId = lowerTerm.ParentNodeId,
                FlowWeight = 0.5f,
                MurrayRadiusMm = rBridge,
                RequiredWallMm = EvaluateLocalWallThicknessMm(rBridge, targets),
                MinBendRadiusMm = p.MinBendRadiusRatio * 2.0f * rBridge,
                IsBridgeEdge = true,
                Points = pts
            };
            for (int k = 0; k < pts.Count; k++)
            {
                bridgeEdge.Points[k] = ProjectSinglePointAgainstSdfs(
                    bridgeEdge.Points[k], EstimateTangent(bridgeEdge.Points, k),
                    rBridge, bridgeEdge.RequiredWallMm, 1.0f, p, targets, sdf, 0.55f, 1.0f);
                bridgeEdge.Radii.Add(rBridge);
                bridgeEdge.EndCircularFades.Add(1.0f);
            }
            edges.Add(bridgeEdge);
        }

        // =====================================================================
        // Phase 4: Exact Tree 1D Blasius + Idelchik Hydraulics & Pre-Balancing
        // =====================================================================

        private static void ComputeTreeHydraulicsAndBalance(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float[] outletAnglesDeg,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            out float[] outletLengths,
            out float[] outletResistances,
            out float[] outletBalanceFactors)
        {
            ComputeTreeHydraulicsCore(nodes, edges, p, out outletLengths, out outletResistances);

            float sumR = 0f;
            for (int i = 0; i < PathCount; i++)
                sumR += outletResistances[i];
            float meanR = MathF.Max(1e-9f, sumR / PathCount);

            outletBalanceFactors = new float[PathCount];
            for (int i = 0; i < PathCount; i++)
            {
                float f1D = Math.Clamp(MathF.Pow(outletResistances[i] / meanR, 0.21f), 0.72f, 1.38f);
                float fBal = 1.0f + p.HydraulicBalanceGain * (f1D - 1.0f);
                float fTilt = 1.0f + p.ResidualThroatTilt * MathF.Cos(outletAnglesDeg[i] * DegToRad);
                outletBalanceFactors[i] = Math.Clamp(fBal * fTilt, 0.84f, 1.32f);
            }

            // Apply HydraulicBalanceGain & ResidualThroatTilt smoothly on free terminal edges
            // Preserving r >= targets.MinBranchRadiusMm whenever pre-balance radius was >= targets.MinBranchRadiusMm
            foreach (MutableEdge edge in edges)
            {
                if (edge.IsBridgeEdge) continue;
                MutableNode child = nodes[edge.ChildNodeId];
                if (child.Kind != VascularTreeNodeKind.OutletTerminal || child.OutletIndex < 0)
                    continue;

                float bf = outletBalanceFactors[child.OutletIndex];
                int n = edge.Points.Count;
                for (int k = 0; k < n; k++)
                {
                    float u = n > 1 ? k / (float)(n - 1) : 0f;
                    float win = SmoothStep(u / 0.22f) * (1.0f - SmoothStep((u - 0.74f) / 0.24f));
                    float rBase = edge.Radii[k];
                    float rNew = rBase * (1.0f + win * (bf - 1.0f));
                    if (rBase >= targets.MinBranchRadiusMm)
                        rNew = MathF.Max(targets.MinBranchRadiusMm, rNew);
                    else
                        rNew = MathF.Max(0.5f, rNew);
                    edge.Radii[k] = rNew;
                }
            }
        }

        private static void ComputeTreeHydraulicsCore(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingParams p,
            out float[] outletLengths,
            out float[] outletDp)
        {
            var edgeDp = new float[edges.Count];
            var edgeLen = new float[edges.Count];
            float qUnitM3S = TotalVolumetricFlowM3S / PathCount;

            for (int eId = 0; eId < edges.Count; eId++)
            {
                MutableEdge e = edges[eId];
                if (e.IsBridgeEdge) continue;

                float qM3S = e.FlowWeight * qUnitM3S;
                float totalL = 0f;
                float dpFric = 0f;
                float dpBend = 0f;

                for (int k = 1; k < e.Points.Count; k++)
                {
                    float dsMm = Vector3.Distance(e.Points[k], e.Points[k - 1]);
                    totalL += dsMm;
                    float dsM = dsMm * 1e-3f;
                    float rMidMm = 0.5f * (e.Radii[k - 1] + e.Radii[k]);
                    float dM = MathF.Max(1.0e-3f, 2.0f * rMidMm * 1e-3f);
                    float area = 0.25f * MathF.PI * dM * dM;
                    float vel = qM3S / area;
                    float re = MathF.Max(100.0f, WaterDensityKgM3 * vel * dM / WaterViscosityPaS);
                    float fBlasius = 0.3164f * MathF.Pow(re, -0.25f);
                    float qDyn = 0.5f * WaterDensityKgM3 * vel * vel;

                    dpFric += fBlasius * (dsM / dM) * qDyn;

                    if (k < e.Points.Count - 1)
                    {
                        Vector3 tPrev = EstimateTangent(e.Points, k - 1);
                        Vector3 tCurr = EstimateTangent(e.Points, k);
                        float dAlpha = MathF.Acos(Math.Clamp(Vector3.Dot(tPrev, tCurr), -1f, 1f));
                        float rcMm = ComputeDiscreteCircumradius(e.Points[k - 1], e.Points[k], e.Points[k + 1]);
                        float rcOverD = Math.Clamp(rcMm / MathF.Max(1.0f, 2.0f * e.Radii[k]), 0.6f, 25.0f);
                        // Idelchik smooth bend loss coefficient scaled by bend angle
                        float zetaBend = (0.21f / MathF.Sqrt(rcOverD)) * (dAlpha / (0.5f * MathF.PI));
                        dpBend += zetaBend * qDyn;
                    }
                }

                // Idelchik Y-junction loss at child bifurcation
                float dpY = 0f;
                MutableNode parent = nodes[e.ParentNodeId];
                if (parent.Kind == VascularTreeNodeKind.Bifurcation && parent.ParentEdgeId >= 0 && e.Points.Count >= 2)
                {
                    MutableEdge pe = edges[parent.ParentEdgeId];
                    if (pe.Points.Count >= 2)
                    {
                        Vector3 tParent = EstimateFinalEdgeDirection(pe.Points);
                        Vector3 tChild = EstimateInitialEdgeDirection(e.Points);
                        float branchHalfAngle = MathF.Acos(Math.Clamp(Vector3.Dot(tParent, tChild), -1f, 1f));
                        float dM = MathF.Max(1.0e-3f, 2.0f * e.Radii[0] * 1e-3f);
                        float vel = qM3S / (0.25f * MathF.PI * dM * dM);
                        float zetaY = 0.10f + 0.35f * MathF.Pow(MathF.Sin(branchHalfAngle), 2.0f);
                        dpY = zetaY * 0.5f * WaterDensityKgM3 * vel * vel;
                    }
                }

                edgeLen[eId] = totalL;
                edgeDp[eId] = dpFric + dpBend + dpY;
            }

            outletLengths = new float[PathCount];
            outletDp = new float[PathCount];
            var nodeLen = new float[nodes.Count];
            var nodeDp = new float[nodes.Count];

            var stack = new Stack<int>();
            stack.Push(0);
            while (stack.Count > 0)
            {
                int nId = stack.Pop();
                MutableNode node = nodes[nId];
                if (node.Kind == VascularTreeNodeKind.OutletTerminal && node.OutletIndex >= 0)
                {
                    outletLengths[node.OutletIndex] = nodeLen[nId];
                    outletDp[node.OutletIndex] = nodeDp[nId];
                }

                foreach (int ceId in node.ChildEdgeIds)
                {
                    MutableEdge ce = edges[ceId];
                    nodeLen[ce.ChildNodeId] = nodeLen[nId] + edgeLen[ceId];
                    nodeDp[ce.ChildNodeId] = nodeDp[nId] + edgeDp[ceId];
                    stack.Push(ce.ChildNodeId);
                }
            }
            _ = p;
        }

        private static VascularTree FreezeTree(List<MutableNode> nodes, List<MutableEdge> edges)
        {
            var frozenNodes = new VascularTreeNode[nodes.Count];
            for (int i = 0; i < nodes.Count; i++)
            {
                MutableNode n = nodes[i];
                frozenNodes[i] = new VascularTreeNode(
                    Id: n.Id,
                    Kind: n.Kind,
                    Position: n.Position,
                    Tangent: n.Tangent,
                    ParentEdgeId: n.ParentEdgeId,
                    ChildEdgeIds: n.ChildEdgeIds.ToArray(),
                    OutletIndex: n.OutletIndex);
            }

            var frozenEdges = new VascularTreeEdge[edges.Count];
            for (int i = 0; i < edges.Count; i++)
            {
                MutableEdge e = edges[i];
                frozenEdges[i] = new VascularTreeEdge(
                    Id: e.Id,
                    ParentNodeId: e.ParentNodeId,
                    ChildNodeId: e.ChildNodeId,
                    FlowWeight: e.FlowWeight,
                    MurrayRadiusMm: e.MurrayRadiusMm,
                    Points: e.Points.ToArray(),
                    Radii: e.Radii.ToArray(),
                    EndCircularFades: e.EndCircularFades.ToArray(),
                    IsBridgeEdge: e.IsBridgeEdge);
            }

            return new VascularTree(frozenNodes, frozenEdges);
        }

        private static VascularPath[] BuildDerivedPaths(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            float[] outletAnglesDeg,
            bool[] isUpperOutlet,
            float[] outletLengths,
            float[] outletResistances,
            float[] outletBalanceFactors)
        {
            var termNodeByOutlet = new int[PathCount];
            for (int i = 0; i < nodes.Count; i++)
            {
                if (nodes[i].Kind == VascularTreeNodeKind.OutletTerminal && nodes[i].OutletIndex >= 0)
                    termNodeByOutlet[nodes[i].OutletIndex] = i;
            }

            var paths = new VascularPath[PathCount];
            for (int oIdx = 0; oIdx < PathCount; oIdx++)
            {
                var chain = new List<MutableEdge>(8);
                int cur = termNodeByOutlet[oIdx];
                while (nodes[cur].ParentEdgeId >= 0)
                {
                    MutableEdge e = edges[nodes[cur].ParentEdgeId];
                    chain.Add(e);
                    cur = e.ParentNodeId;
                }
                chain.Reverse();

                var pts = new List<Vector3>(48);
                var rads = new List<float>(48);
                var mults = new List<float>(48);

                for (int eIdx = 0; eIdx < chain.Count; eIdx++)
                {
                    MutableEdge e = chain[eIdx];
                    int startK = eIdx == 0 ? 0 : 1;
                    for (int k = startK; k < e.Points.Count; k++)
                    {
                        pts.Add(e.Points[k]);
                        rads.Add(e.Radii[k]);
                        mults.Add(e.FlowWeight);
                    }
                }

                paths[oIdx] = new VascularPath(
                    OutletIndex: oIdx,
                    OutletAngleDeg: outletAnglesDeg[oIdx],
                    IsUpperSide: isUpperOutlet[oIdx],
                    Points: pts,
                    FluidRadii: rads,
                    LocalMultiplicity: mults,
                    PathLengthMm: outletLengths[oIdx],
                    ResistanceIndex: outletResistances[oIdx],
                    BalanceFactor: outletBalanceFactors[oIdx]);
            }

            return paths;
        }

        // =====================================================================
        // Diagnostics & Geometric Helpers
        // =====================================================================

        private static float ComputeMeanPairwiseSpread(IReadOnlyList<VascularPath> paths)
        {
            const int SamplesPerPath = 20;
            int n = paths.Count;
            var resampled = new Vector3[n][];

            for (int i = 0; i < n; i++)
            {
                resampled[i] = SampleArcWindow(paths[i].Points, 0.15f, 0.80f, SamplesPerPath);
            }

            double sum = 0.0;
            int count = 0;
            for (int i = 0; i < n; i++)
            {
                for (int j = i + 1; j < n; j++)
                {
                    if (paths[i].IsUpperSide != paths[j].IsUpperSide)
                        continue;

                    for (int s = 0; s < SamplesPerPath; s++)
                    {
                        Vector3 pt = resampled[i][s];
                        float bestSq = float.MaxValue;
                        IReadOnlyList<Vector3> ptsJ = paths[j].Points;
                        for (int t = 0; t < ptsJ.Count - 1; t++)
                        {
                            Vector3 q = ClosestPointOnSegment(pt, ptsJ[t], ptsJ[t + 1]);
                            float dSq = Vector3.DistanceSquared(pt, q);
                            if (dSq < bestSq) bestSq = dSq;
                        }
                        sum += MathF.Sqrt(bestSq);
                        count++;
                    }
                }
            }

            return count > 0 ? (float)(sum / count) : 0f;
        }

        private static Vector3[] SampleArcWindow(IReadOnlyList<Vector3> pts, float uStart, float uEnd, int sampleCount)
        {
            var result = new Vector3[sampleCount];
            if (pts.Count == 0) return result;
            if (pts.Count == 1)
            {
                Array.Fill(result, pts[0]);
                return result;
            }

            var cum = new float[pts.Count];
            for (int i = 1; i < pts.Count; i++)
                cum[i] = cum[i - 1] + Vector3.Distance(pts[i], pts[i - 1]);
            float total = MathF.Max(1e-5f, cum[^1]);

            int seg = 0;
            for (int s = 0; s < sampleCount; s++)
            {
                float u = uStart + (uEnd - uStart) * (s / (float)Math.Max(1, sampleCount - 1));
                float target = u * total;
                while (seg < pts.Count - 2 && cum[seg + 1] < target)
                    seg++;
                float span = cum[seg + 1] - cum[seg];
                float frac = span > 1e-6f ? (target - cum[seg]) / span : 0f;
                result[s] = Vector3.Lerp(pts[seg], pts[seg + 1], frac);
            }
            return result;
        }

        private static Vector3 ProjectPointToGridClearance(
            Vector3 pos,
            float reqClearance,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            for (int it = 0; it < 4; it++)
            {
                float dRad = sdf.RadialKeepIn.EvaluateDistanceAndGradient(pos, out Vector3 gR);
                if (dRad < reqClearance) pos += (reqClearance - dRad) * gR;

                float dAx = sdf.AxialKeepIn.EvaluateDistanceAndGradient(pos, out Vector3 gZ);
                if (dAx < reqClearance) pos += (reqClearance - dAx) * gZ;

                for (int b = 0; b < sdf.BoltObstacles.Length; b++)
                {
                    float dB = sdf.BoltObstacles[b].EvaluateDistanceAndGradient(pos, out Vector3 gB);
                    float reqB = reqClearance + targets.MinRequiredBoltClearanceMm;
                    if (dB < reqB) pos += (reqB - dB) * gB;
                }

                for (int c = 0; c < sdf.CapsuleObstacles.Length; c++)
                {
                    float dC = sdf.CapsuleObstacles[c].EvaluateDistanceAndGradient(pos, out Vector3 gC);
                    float reqC = reqClearance + targets.MinRequiredObstacleClearanceMm;
                    if (dC < reqC) pos += (reqC - dC) * gC;
                }

                float dH = sdf.Sw24Obstacle.EvaluateDistanceAndGradient(pos, out Vector3 gH);
                float reqH = reqClearance + targets.MinRequiredObstacleClearanceMm + 1.0f;
                if (dH < reqH) pos += (reqH - dH) * gH;
            }
            _ = p;
            return pos;
        }

        private static float EvaluateContinuousElevationTarget(
            Vector3 pos,
            StatorCoolingRingParams p,
            StatorSdfContext sdf)
        {
            float theta = MathF.Atan2(pos.Y, pos.X);
            float zTarget = p.ElevationBaseMm + p.ElevationTiltMm * 0.5f * (1.0f + MathF.Cos(theta));

            float minObsDist = float.MaxValue;
            for (int c = 0; c < sdf.RawCapsules.Length; c++)
                minObsDist = MathF.Min(minObsDist, DistancePointToSegment(pos, sdf.RawCapsules[c].Start, sdf.RawCapsules[c].End) - sdf.RawCapsules[c].RadiusMm);

            if (minObsDist < 22.0f)
            {
                float wNear = 1.0f - Math.Clamp(minObsDist / 22.0f, 0f, 1f);
                zTarget += 6.5f * wNear * p.ObstacleOverpassBias;
            }

            return zTarget;
        }

        private static void UpdateEdgeBoundsAndArcs(
            List<MutableEdge> edges,
            Vector3[] edgeMin,
            Vector3[] edgeMax,
            float[][] edgeArcs,
            float[] edgeTotalLen)
        {
            for (int i = 0; i < edges.Count; i++)
            {
                List<Vector3> pts = edges[i].Points;
                int n = pts.Count;
                if (edgeArcs[i] == null || edgeArcs[i].Length != n)
                    edgeArcs[i] = new float[n];

                Vector3 mn = pts[0];
                Vector3 mx = pts[0];
                float total = 0f;
                edgeArcs[i][0] = 0f;
                for (int k = 1; k < n; k++)
                {
                    Vector3 v = pts[k];
                    mn = Vector3.Min(mn, v);
                    mx = Vector3.Max(mx, v);
                    total += Vector3.Distance(v, pts[k - 1]);
                    edgeArcs[i][k] = total;
                }
                edgeMin[i] = mn;
                edgeMax[i] = mx;
                edgeTotalLen[i] = total;
            }
        }

        private static void ResampleEdgePreservingEnds(MutableEdge edge, bool preserveLastTwo)
        {
            int n = edge.Points.Count;
            if (n < 4) return;

            int endLimit = preserveLastTwo ? n - 2 : n - 1;
            if (endLimit <= 1) return;

            var sub = new List<Vector3>(endLimit + 1);
            for (int k = 0; k <= endLimit; k++)
                sub.Add(edge.Points[k]);

            List<Vector3> resampled = ResamplePolyline(sub, endLimit + 1);
            for (int k = 1; k < endLimit; k++)
                edge.Points[k] = resampled[k];
        }

        private static List<Vector3> ResamplePolyline(IReadOnlyList<Vector3> pts, int count)
        {
            int targetCount = Math.Max(2, count);
            var result = new List<Vector3>(targetCount);
            if (pts.Count == 0) return result;
            if (pts.Count == 1)
            {
                for (int i = 0; i < targetCount; i++) result.Add(pts[0]);
                return result;
            }

            var cum = new float[pts.Count];
            for (int i = 1; i < pts.Count; i++)
                cum[i] = cum[i - 1] + Vector3.Distance(pts[i], pts[i - 1]);

            float total = cum[^1];
            if (total < 1e-6f)
            {
                for (int i = 0; i < targetCount; i++)
                    result.Add(Vector3.Lerp(pts[0], pts[^1], i / (float)(targetCount - 1)));
                return result;
            }

            result.Add(pts[0]);
            int seg = 0;
            for (int k = 1; k < targetCount - 1; k++)
            {
                float target = total * (k / (float)(targetCount - 1));
                while (seg < pts.Count - 2 && cum[seg + 1] < target)
                    seg++;
                float span = cum[seg + 1] - cum[seg];
                float frac = span > 1e-6f ? (target - cum[seg]) / span : 0f;
                result.Add(Vector3.Lerp(pts[seg], pts[seg + 1], frac));
            }
            result.Add(pts[^1]);
            return result;
        }

        private static float ComputePolylineLength(IReadOnlyList<Vector3> pts)
        {
            float len = 0f;
            for (int i = 1; i < pts.Count; i++)
                len += Vector3.Distance(pts[i], pts[i - 1]);
            return len;
        }

        private static float ComputeDiscreteCircumradius(Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 u = b - a;
            Vector3 v = c - b;
            Vector3 w = c - a;
            float lu = u.Length();
            float lv = v.Length();
            float lw = w.Length();
            float crossLen = Vector3.Cross(u, v).Length();
            if (crossLen < 1e-6f) return float.PositiveInfinity;
            return (lu * lv * lw) / (2.0f * crossLen);
        }

        private static float RingCylindricalDist(float angA, float rA, float zA, float angB, float rB, float zB)
        {
            float rAvg = 0.5f * (rA + rB);
            float dArc = rAvg * MathF.Abs(angA - angB);
            float dR = rA - rB;
            float dZ = zA - zB;
            return MathF.Sqrt(dArc * dArc + dR * dR + dZ * dZ);
        }

        private static float RingArcDistance(Vector3 a, Vector3 b)
        {
            float rA = MathF.Sqrt(a.X * a.X + a.Y * a.Y);
            float rB = MathF.Sqrt(b.X * b.X + b.Y * b.Y);
            float angA = MathF.Atan2(a.Y, a.X);
            float angB = MathF.Atan2(b.Y, b.X);
            float dAng = MathF.Abs(NormalizeAngleSignedRad(angA - angB));
            float arc = 0.5f * (rA + rB) * dAng;
            float dr = rA - rB;
            float dz = a.Z - b.Z;
            return MathF.Sqrt(arc * arc + dr * dr + dz * dz);
        }

        private static Vector3 EstimateInitialEdgeDirection(IReadOnlyList<Vector3> pts)
        {
            if (pts.Count < 2) return Vector3.UnitX;
            Vector3 d = pts[1] - pts[0];
            return d.LengthSquared() > 1e-10f ? Vector3.Normalize(d) : Vector3.UnitX;
        }

        private static Vector3 EstimateFinalEdgeDirection(IReadOnlyList<Vector3> pts)
        {
            if (pts.Count < 2) return Vector3.UnitX;
            Vector3 d = pts[^1] - pts[^2];
            return d.LengthSquared() > 1e-10f ? Vector3.Normalize(d) : Vector3.UnitX;
        }

        private static Vector3 EstimateTangent(IReadOnlyList<Vector3> pts, int index)
        {
            if (pts.Count < 2) return Vector3.UnitZ;
            Vector3 d = index == 0
                ? pts[1] - pts[0]
                : index == pts.Count - 1
                    ? pts[^1] - pts[^2]
                    : pts[index + 1] - pts[index - 1];
            return d.LengthSquared() > 1e-10f ? Vector3.Normalize(d) : Vector3.UnitZ;
        }

        private static float SegmentToSegmentDistance(
            Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2,
            out float s, out float t)
        {
            Vector3 d1 = q1 - p1;
            Vector3 d2 = q2 - p2;
            Vector3 r = p1 - p2;
            float a = Vector3.Dot(d1, d1);
            float e = Vector3.Dot(d2, d2);
            float f = Vector3.Dot(d2, r);

            if (a <= 1e-8f && e <= 1e-8f)
            {
                s = 0f;
                t = 0f;
                return Vector3.Distance(p1, p2);
            }
            if (a <= 1e-8f)
            {
                s = 0f;
                t = Math.Clamp(f / e, 0f, 1f);
            }
            else
            {
                float c = Vector3.Dot(d1, r);
                if (e <= 1e-8f)
                {
                    t = 0f;
                    s = Math.Clamp(-c / a, 0f, 1f);
                }
                else
                {
                    float b = Vector3.Dot(d1, d2);
                    float denom = a * e - b * b;
                    s = denom != 0f ? Math.Clamp((b * f - c * e) / denom, 0f, 1f) : 0f;
                    t = (b * s + f) / e;
                    if (t < 0f)
                    {
                        t = 0f;
                        s = Math.Clamp(-c / a, 0f, 1f);
                    }
                    else if (t > 1f)
                    {
                        t = 1f;
                        s = Math.Clamp((b - c) / a, 0f, 1f);
                    }
                }
            }

            Vector3 c1 = p1 + s * d1;
            Vector3 c2 = p2 + t * d2;
            return Vector3.Distance(c1, c2);
        }

        private static RibSegment? FindBestCollisionFreeRibToNetwork(
            Vector3 start,
            VascularNetwork network,
            StatorCoolingRingTargets targets,
            ObstacleCapsule[] obstacles,
            float startR,
            float midR,
            float endR,
            float minTargetZ,
            float maxDistance,
            float minZAllowed,
            float minBoltClearanceExtra)
        {
            RibSegment? best = null;
            float bestDistSq = maxDistance * maxDistance;

            foreach (VascularTreeEdge edge in network.Tree.Edges)
            {
                int n = edge.Points.Count;
                for (int s = 1; s < n - 1; s++)
                {
                    Vector3 pt = edge.Points[s];
                    if (pt.Z < minTargetZ) continue;
                    float dSq = Vector3.DistanceSquared(start, pt);
                    if (dSq >= bestDistSq || dSq < 4.0f) continue;

                    if (IsSegmentCollisionFree(start, pt, startR, midR, endR, targets, obstacles, minZAllowed, minBoltClearanceExtra))
                    {
                        bestDistSq = dSq;
                        best = new RibSegment(start, pt, startR, midR, endR);
                    }
                }
            }

            return best;
        }

        private static bool IsSegmentCollisionFree(
            Vector3 start,
            Vector3 end,
            float startR,
            float midR,
            float endR,
            StatorCoolingRingTargets targets,
            ObstacleCapsule[] obstacles,
            float minZAllowed,
            float minBoltClearanceExtra)
        {
            const int Samples = 9;
            float requiredBoltDist = targets.BoltKeepOutRadiusMm + minBoltClearanceExtra;

            for (int k = 0; k < Samples; k++)
            {
                float t = k / (float)(Samples - 1);
                Vector3 pt = Vector3.Lerp(start, end, t);
                float rRib = t <= 0.5f
                    ? startR + (midR - startR) * (2.0f * t)
                    : midR + (endR - midR) * (2.0f * (t - 0.5f));

                float rXY = MathF.Sqrt(pt.X * pt.X + pt.Y * pt.Y);
                if (rXY - rRib < targets.MinInnerRadiusMm + 0.5f) return false;
                if (rXY + rRib > targets.MaxOuterRadiusMm - 0.5f) return false;
                if (pt.Z + rRib > targets.MaxTotalHeightMm - 0.5f) return false;
                if (pt.Z - rRib < minZAllowed) return false;

                float rInletAxis = ComputeInletAxisDistance(pt);
                if ((rInletAxis > 4.0f || pt.X < -85.0f) && (pt.X - rRib < StatorCoolingRingConstants.HexRibClearanceXMm))
                    return false;

                foreach (ObstacleCapsule obs in obstacles)
                {
                    float distObs = DistancePointToSegment(pt, obs.Start, obs.End);
                    if (distObs - obs.RadiusMm - rRib < 2.0f)
                        return false;
                }

                foreach (float boltDeg in StatorCoolingRingConstants.BoltAnglesDeg)
                {
                    float bRad = boltDeg * DegToRad;
                    float bx = targets.BoltCircleRadiusMm * MathF.Cos(bRad);
                    float by = targets.BoltCircleRadiusMm * MathF.Sin(bRad);
                    Vector3 axisPt = new(bx, by, Math.Clamp(pt.Z, 0f, targets.MaxTotalHeightMm));
                    float distBolt = Vector3.Distance(pt, axisPt);
                    if (distBolt - rRib < requiredBoltDist)
                        return false;
                }
            }

            return true;
        }

        private static float ComputeBoltClearance(
            Vector3 center,
            Vector3 localZ,
            float rFluid,
            float wall,
            float aspect,
            float endCircularFade,
            StatorCoolingRingTargets targets)
        {
            float minClearance = float.MaxValue;
            foreach (float deg in StatorCoolingRingConstants.BoltAnglesDeg)
            {
                float rad = deg * DegToRad;
                float bx = targets.BoltCircleRadiusMm * MathF.Cos(rad);
                float by = targets.BoltCircleRadiusMm * MathF.Sin(rad);

                float clampedZ = Math.Clamp(center.Z, 0f, targets.MaxTotalHeightMm);
                float dx = bx - center.X;
                float dy = by - center.Y;
                float dxy = MathF.Sqrt(dx * dx + dy * dy);

                Vector3 nearestOnCylinder;
                if (dxy > 1e-5f)
                {
                    float scale = MathF.Max(0f, dxy - targets.BoltKeepOutRadiusMm) / dxy;
                    nearestOnCylinder = dxy <= targets.BoltKeepOutRadiusMm
                        ? new Vector3(center.X, center.Y, clampedZ)
                        : new Vector3(center.X + dx * scale, center.Y + dy * scale, clampedZ);
                }
                else
                {
                    nearestOnCylinder = new Vector3(center.X, center.Y, clampedZ);
                }

                Vector3 toBolt = nearestOnCylinder - center;
                float dist = toBolt.Length();
                float dirRadius = dist > 1e-5f
                    ? EvaluateTeardropCrossSectionRadius(rFluid, aspect, toBolt / dist, localZ, endCircularFade) + wall
                    : EvaluateTeardropCrossSectionRadius(rFluid, aspect, Vector3.UnitX, localZ, endCircularFade) + wall;

                float clearance = dxy <= targets.BoltKeepOutRadiusMm && center.Z >= 0f && center.Z <= targets.MaxTotalHeightMm
                    ? (dxy - targets.BoltKeepOutRadiusMm) - dirRadius
                    : dist - dirRadius;

                if (clearance < minClearance)
                    minClearance = clearance;
            }
            return minClearance;
        }

        private static float ComputeObstacleClearance(
            Vector3 center,
            Vector3 localZ,
            float rFluid,
            float wall,
            float aspect,
            float endCircularFade,
            ObstacleCapsule[] obstacles)
        {
            float minClearance = float.MaxValue;
            foreach (ObstacleCapsule obs in obstacles)
            {
                Vector3 closest = ClosestPointOnSegment(center, obs.Start, obs.End);
                Vector3 toObs = closest - center;
                float dist = toObs.Length();

                float dirRadius = dist > 1e-5f
                    ? EvaluateTeardropCrossSectionRadius(rFluid, aspect, toObs / dist, localZ, endCircularFade) + wall
                    : EvaluateTeardropCrossSectionRadius(rFluid, aspect, -Vector3.UnitZ, localZ, endCircularFade) + wall;

                float clearance = dist - obs.RadiusMm - dirRadius;
                if (clearance < minClearance)
                    minClearance = clearance;
            }
            return minClearance;
        }

        private static float ComputeInletAxisDistance(Vector3 pt)
        {
            float dz = pt.Z - StatorCoolingRingConstants.DefaultInletZMm;
            return MathF.Sqrt(pt.Y * pt.Y + dz * dz);
        }

        private static Vector3 ClosestPointOnSegment(Vector3 p, Vector3 a, Vector3 b)
        {
            Vector3 ab = b - a;
            float abLenSq = ab.LengthSquared();
            float t = abLenSq > 1e-8f ? Math.Clamp(Vector3.Dot(p - a, ab) / abLenSq, 0f, 1f) : 0f;
            return a + t * ab;
        }

        private static float DistancePointToSegment(Vector3 p, Vector3 a, Vector3 b)
            => Vector3.Distance(p, ClosestPointOnSegment(p, a, b));

        private static int WorldToGridIndex(Vector3 pos)
        {
            int ix = Math.Clamp((int)MathF.Round((pos.X - GridOriginXY) / GridSpacing), 0, GridNx - 1);
            int iy = Math.Clamp((int)MathF.Round((pos.Y - GridOriginXY) / GridSpacing), 0, GridNy - 1);
            int iz = Math.Clamp((int)MathF.Round((pos.Z - GridOriginZ) / GridSpacing), 0, GridNz - 1);
            return (iz * GridNy + iy) * GridNx + ix;
        }

        private static void DecodeGridIndex(int idx, out int ix, out int iy, out int iz)
        {
            int xy = GridNx * GridNy;
            iz = idx / xy;
            int rem = idx - iz * xy;
            iy = rem / GridNx;
            ix = rem - iy * GridNx;
        }

        private static Vector3 GridIndexToWorld(int ix, int iy, int iz)
            => new(GridOriginXY + ix * GridSpacing, GridOriginXY + iy * GridSpacing, GridOriginZ + iz * GridSpacing);

        private static float NormalizeAngleSignedDeg(float angleDeg)
        {
            float wrapped = ((angleDeg + 180.0f) % 360.0f + 360.0f) % 360.0f - 180.0f;
            return wrapped <= -180.0f ? wrapped + 360.0f : wrapped;
        }

        private static float NormalizeAngleSignedRad(float angleRad)
        {
            const float TwoPi = 2.0f * MathF.PI;
            float wrapped = ((angleRad + MathF.PI) % TwoPi + TwoPi) % TwoPi - MathF.PI;
            return wrapped <= -MathF.PI ? wrapped + TwoPi : wrapped;
        }

        private static float SmoothStep(float t)
        {
            float x = Math.Clamp(t, 0f, 1f);
            return x * x * (3f - 2f * x);
        }

        private sealed class BinaryMinHeap
        {
            private int[] _keys;
            private float[] _prios;
            public int Count { get; private set; }

            public BinaryMinHeap(int capacity)
            {
                _keys = new int[capacity];
                _prios = new float[capacity];
            }

            public void Clear() => Count = 0;

            public void Push(int key, float prio)
            {
                if (Count == _keys.Length)
                {
                    Array.Resize(ref _keys, _keys.Length * 2);
                    Array.Resize(ref _prios, _prios.Length * 2);
                }

                int i = Count++;
                while (i > 0)
                {
                    int parent = (i - 1) >> 1;
                    if (_prios[parent] <= prio) break;
                    _keys[i] = _keys[parent];
                    _prios[i] = _prios[parent];
                    i = parent;
                }
                _keys[i] = key;
                _prios[i] = prio;
            }

            public int Pop()
            {
                int root = _keys[0];
                int last = --Count;
                if (last > 0)
                {
                    int k = _keys[last];
                    float p = _prios[last];
                    int i = 0;
                    int half = last >> 1;
                    while (i < half)
                    {
                        int left = (i << 1) + 1;
                        int right = left + 1;
                        int smallest = (right < last && _prios[right] < _prios[left]) ? right : left;
                        if (p <= _prios[smallest]) break;
                        _keys[i] = _keys[smallest];
                        _prios[i] = _prios[smallest];
                        i = smallest;
                    }
                    _keys[i] = k;
                    _prios[i] = p;
                }
                return root;
            }
        }
    }
}
