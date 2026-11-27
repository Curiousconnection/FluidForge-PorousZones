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
    public static partial class StatorCoolingRingVascularEngine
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

        // Phase 3 PBD parameters (tuned for < 85 ms Release with full convergence)
        private const int PbdActiveIterations = 16;
        private const int PbdGaussSeidelIterations = 5;
        private const int PbdTotalIterations = PbdActiveIterations + PbdGaussSeidelIterations;
        private const int PbdResampleInterval = 8;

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
            public float InitialLengthMm;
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
        /// Evaluates the frame-invariant, everywhere C1-smooth 45-degree self-supporting DfAM teardrop cross-section radius
        /// (or circular/elliptical profile) in world radial direction <paramref name="dirWorld"/>,
        /// seamlessly blending to a circle on segments aligned with <paramref name="buildDirection"/>.
        /// </summary>
        public static float EvaluateTeardropCrossSectionRadius(
            float fluidRadiusMm,
            float aspect,
            Vector3 dirWorld,
            Vector3 localZ,
            float endCircularFade = 1.0f,
            CrossSectionProfile profile = CrossSectionProfile.SmoothTeardrop45,
            Vector3? buildDirection = null)
        {
            if (profile == CrossSectionProfile.Circular)
                return fluidRadiusMm;

            Vector3 unitTan = localZ.LengthSquared() > 1e-8f ? Vector3.Normalize(localZ) : Vector3.UnitZ;
            Vector3 buildDir = buildDirection.HasValue && buildDirection.Value.LengthSquared() > 1e-8f
                ? Vector3.Normalize(buildDirection.Value)
                : Vector3.UnitZ;

            float tanDotBuild = Math.Clamp(Vector3.Dot(unitTan, buildDir), -1f, 1f);
            Vector3 upProj = buildDir - tanDotBuild * unitTan;
            float upProjLen = upProj.Length();
            float horizWeight = upProjLen * Math.Clamp(endCircularFade, 0f, 1f);

            float safeAspect = MathF.Max(0.25f, aspect);
            float sqrtAspect = MathF.Sqrt(safeAspect);
            float a = fluidRadiusMm / sqrtAspect;
            float b = fluidRadiusMm * sqrtAspect;

            float aEff = fluidRadiusMm + horizWeight * (a - fluidRadiusMm);
            float bEff = fluidRadiusMm + horizWeight * (b - fluidRadiusMm);

            if (upProjLen <= 1e-5f || horizWeight <= 1e-6f)
                return fluidRadiusMm;

            Vector3 upAxis = upProj / upProjLen;
            Vector3 unitDir = dirWorld.LengthSquared() > 1e-8f ? Vector3.Normalize(dirWorld) : upAxis;
            float cosUp = Math.Clamp(Vector3.Dot(unitDir, upAxis), -1f, 1f);
            float sinHoriz = MathF.Sqrt(MathF.Max(0f, 1f - cosUp * cosUp));

            float denomSq = MathF.Max(1e-6f, (bEff * sinHoriz) * (bEff * sinHoriz) + (aEff * cosUp) * (aEff * cosUp));
            float rEllipse = (aEff * bEff) / MathF.Sqrt(denomSq);

            if (profile == CrossSectionProfile.Elliptical)
                return rEllipse;

            // Roof activates strictly above the exact 45-deg ellipse tangent point (0.0 mm jump at equator, C1 smooth)
            if (cosUp <= 0f || aEff * aEff * cosUp <= bEff * bEff * sinHoriz)
                return rEllipse;

            const float Sqrt2 = 1.41421356237f;
            const float InvSqrt2 = 0.70710678118f;

            float c = MathF.Sqrt(aEff * aEff + bEff * bEff);
            float rf = 0.28f * MathF.Min(aEff, bEff);
            float zc = c - Sqrt2 * rf;
            float xf = rf * InvSqrt2;
            float zf = zc + xf;

            float rTeardrop;
            if (zf * sinHoriz < xf * cosUp)
            {
                // Exact ray-circle intersection with C1-tangent apex fillet centered at (0, zc)
                float disc = MathF.Max(0f, rf * rf - (zc * sinHoriz) * (zc * sinHoriz));
                rTeardrop = zc * cosUp + MathF.Sqrt(disc);
            }
            else
            {
                // Exact 45-degree tangent roof line x + z = c
                rTeardrop = c / MathF.Max(1e-4f, sinHoriz + cosUp);
            }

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
            => BuildVascularNetworkCore(p, targets, raiseLevel: 0, nodeSpacingScale: 1.0f, lambdaCap: float.PositiveInfinity);

        private static VascularNetwork BuildVascularNetworkCore(
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            int raiseLevel,
            float nodeSpacingScale,
            float lambdaCap,
            bool stackFree = false)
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
            float yImpulse = -0.35f * p.UpperLowerSplitBias;
            Vector3 rootSplitPos = ProjectPointToGridClearance(
                new Vector3(-86.2f, yImpulse, StatorCoolingRingConstants.DefaultInletZMm),
                targets.InletRadiusMm * 0.85f + 3.0f,
                p, targets, sdf);
            rootSplitPos.X = Math.Clamp(rootSplitPos.X, -87.2f, -84.8f);
            rootSplitPos.Y = Math.Clamp(rootSplitPos.Y, -0.45f, 0.45f);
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

            // v4.2: the first outlet of each side hangs directly at the side head (room in front of the first outlet)
            NormalizeFrontTopology(nodes, edges, p, targets);

            // Phase 3 (v4.2): constructive, valid-by-construction geometry (junction templates + fillet routing on lanes)
            ConstructValidByConstructionGeometry(nodes, edges, p, targets, sdf, raiseLevel, nodeSpacingScale, lambdaCap, stackFree);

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
        /// Builds the network and evaluates all hard gates on exactly the delivered curves (plan B7 entry point).
        /// Stage 0 is the raw build; repair stages are only entered on a gate violation.
        /// </summary>
        public static VascularBuildResult BuildValidatedNetwork(
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            StatorCoolingRingParams? homotopyBase = null)
        {
            ArgumentNullException.ThrowIfNull(targets);

            // Stage 0: raw constructive build
            VascularNetwork network = BuildVascularNetwork(p, targets);
            StatorCoolingRingPackagingReport report = EvaluateAnalyticalPackaging(network, p, targets);
            if (report.IsFeasible)
                return MakeBuildResult(network, report, targets, stage: 0);
            VascularBuildResult best = MakeBuildResult(network, report, targets, stage: 0);
            string rawReason = best.ReasonCode;

            // Stages 1-2: deterministic variants of internal controls only (no gate is touched)
            foreach (var (stage, raise, spacing, lambdaCap, stackFree) in RepairLadderVariants)
            {
                VascularNetwork n = BuildVascularNetworkCore(p, targets, raise, spacing, lambdaCap, stackFree);
                StatorCoolingRingPackagingReport r = EvaluateAnalyticalPackaging(n, p, targets);
                if (r.IsFeasible)
                    return MakeBuildResult(n, r, targets, stage) with { RawReasonCode = rawReason };
                VascularBuildResult cand = MakeBuildResult(n, r, targets, stage);
                if (cand.WorstNormalizedMargin > best.WorstNormalizedMargin)
                    best = cand;
            }

            // Stage 4: homotopy safety net toward the (feasible) base design, 6-step bisection on t
            if (homotopyBase is { } baseP)
            {
                VascularBuildResult? found = null;
                float lo = 0f, hi = 1f;
                for (int it = 0; it < 6; it++)
                {
                    float t = 0.5f * (lo + hi);
                    StatorCoolingRingParams pt = Interpolate(baseP, p, t);
                    VascularNetwork n = BuildVascularNetwork(pt, targets);
                    StatorCoolingRingPackagingReport r = EvaluateAnalyticalPackaging(n, pt, targets);
                    if (r.IsFeasible)
                    {
                        found = MakeBuildResult(n, r, targets, stage: 4, homotopyT: t, effective: ToDictionary(pt));
                        lo = t;
                    }
                    else
                    {
                        hi = t;
                    }
                }
                if (found != null)
                    return found with { RawReasonCode = rawReason };
            }
            return best with { RawReasonCode = rawReason };
        }

        /// <summary>Repair ladder variants: (stage, gap reserve level, node spacing scale, bend-intent cap).</summary>
        private static readonly (int Stage, int Raise, float Spacing, float LambdaCap, bool StackFree)[] RepairLadderVariants =
        {
            (1, 1, 1.00f, float.PositiveInfinity, false),
            (1, 0, 1.00f, 1.60f, false),
            (1, 0, 1.00f, float.PositiveInfinity, true),
            (1, 0, 1.20f, float.PositiveInfinity, false),
            (2, 1, 1.20f, 1.60f, true),
            (2, 2, 1.00f, 1.45f, false),
            (2, 0, 0.85f, 1.45f, true),
        };

        private static StatorCoolingRingParams Interpolate(StatorCoolingRingParams a, StatorCoolingRingParams b, float t)
        {
            float L(float x, float y) => x + t * (y - x);
            return new StatorCoolingRingParams(
                L(a.BranchingAlpha, b.BranchingAlpha), L(a.TargetBranchAngleDeg, b.TargetBranchAngleDeg),
                L(a.MinBendRadiusRatio, b.MinBendRadiusRatio), L(a.PathBalanceWeight, b.PathBalanceWeight),
                L(a.MurrayExponent, b.MurrayExponent), L(a.BaseChannelScale, b.BaseChannelScale),
                L(a.UpperLowerSplitBias, b.UpperLowerSplitBias), L(a.ObstacleOverpassBias, b.ObstacleOverpassBias),
                L(a.CrossSectionAspect, b.CrossSectionAspect), L(a.HydraulicBalanceGain, b.HydraulicBalanceGain),
                L(a.ResidualThroatTilt, b.ResidualThroatTilt));
        }

        private static IReadOnlyDictionary<string, float> ToDictionary(StatorCoolingRingParams p) => new Dictionary<string, float>(StringComparer.Ordinal)
        {
            ["BranchingAlpha"] = p.BranchingAlpha, ["TargetBranchAngleDeg"] = p.TargetBranchAngleDeg,
            ["MinBendRadiusRatio"] = p.MinBendRadiusRatio, ["PathBalanceWeight"] = p.PathBalanceWeight,
            ["MurrayExponent"] = p.MurrayExponent, ["BaseChannelScale"] = p.BaseChannelScale,
            ["UpperLowerSplitBias"] = p.UpperLowerSplitBias, ["ObstacleOverpassBias"] = p.ObstacleOverpassBias,
            ["CrossSectionAspect"] = p.CrossSectionAspect, ["HydraulicBalanceGain"] = p.HydraulicBalanceGain,
            ["ResidualThroatTilt"] = p.ResidualThroatTilt
        };

        private static VascularBuildResult MakeBuildResult(
            VascularNetwork network,
            StatorCoolingRingPackagingReport report,
            StatorCoolingRingTargets targets,
            int stage,
            float homotopyT = 1.0f,
            IReadOnlyDictionary<string, float>? effective = null)
        {
            VascularGateResult[] gates = VascularGateEvaluator.Evaluate(report, targets);
            VascularGateResult worst = VascularGateEvaluator.Worst(gates)!.Value;
            bool ok = VascularGateEvaluator.AllPassed(gates);
            return new VascularBuildResult(
                network,
                report,
                stage,
                ok ? VascularReasonCodes.Ok : VascularReasonCodes.FromGate(worst.Name),
                worst.Name,
                worst.NormalizedMargin,
                homotopyT,
                effective);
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
            VascularQualityLimits limits = VascularQualityLimits.Default;
            CrossSectionSpec section = targets.Section(p);

            float minInnerRadius = float.MaxValue;
            float maxOuterRadius = targets.BoltCircleRadiusMm + StatorCoolingRingConstants.DefaultBoltDomeOuterRadiusMm;
            float maxTotalHeight = 0f;
            float minBoltClearance = float.MaxValue;
            float minObstacleClearance = float.MaxValue;
            float minBranchRadius = float.MaxValue;
            float minBendRadiusRatio = float.MaxValue;
            float minBifAngleDeg = float.MaxValue;
            float maxBifAngleDeg = 0f;
            float maxJunctionTurnAngleDeg = 0f;
            float maxTaperSlope = 0f;
            int locBendEdge = -1, locBendJunction = -1, locMaxBif = -1, locMinBif = -1, locTurn = -1;
            int locExTurn = -1, locGapA = -1, locGapB = -1, locObs = -1, locTaper = -1;
            float locBendArc = -1f;

            const int ChunkSize = 12;
            int edgeCount = tree.Edges.Count;
            var edgeArcs = new float[edgeCount][];
            var edgeTotalLen = new float[edgeCount];
            var edgeMin = new Vector3[edgeCount];
            var edgeMax = new Vector3[edgeCount];
            var chunkMins = new Vector3[edgeCount][];
            var chunkMaxs = new Vector3[edgeCount][];

            for (int eIdx = 0; eIdx < edgeCount; eIdx++)
            {
                VascularTreeEdge edge = tree.Edges[eIdx];
                IReadOnlyList<Vector3> pts = edge.Points;
                IReadOnlyList<float> radii = edge.Radii;
                IReadOnlyList<float> fades = edge.EndCircularFades;
                int n = pts.Count;

                var arcs = new float[n];
                float total = 0f;
                Vector3 eMin = pts[0];
                Vector3 eMax = pts[0];

                int segCount = Math.Max(0, n - 1);
                int numChunks = (segCount + ChunkSize - 1) / ChunkSize;
                var cMins = new Vector3[numChunks];
                var cMaxs = new Vector3[numChunks];
                for (int c = 0; c < numChunks; c++)
                {
                    cMins[c] = new Vector3(float.MaxValue);
                    cMaxs[c] = new Vector3(float.MinValue);
                }

                for (int k = 1; k < n; k++)
                {
                    Vector3 prev = pts[k - 1];
                    Vector3 cur = pts[k];
                    float ds = Vector3.Distance(cur, prev);
                    total += ds;
                    arcs[k] = total;

                    eMin = Vector3.Min(eMin, cur);
                    eMax = Vector3.Max(eMax, cur);

                    int cIdx = (k - 1) / ChunkSize;
                    cMins[cIdx] = Vector3.Min(cMins[cIdx], Vector3.Min(prev, cur));
                    cMaxs[cIdx] = Vector3.Max(cMaxs[cIdx], Vector3.Max(prev, cur));

                    if (ds > 1e-4f)
                    {
                        float slope = MathF.Abs(radii[k] - radii[k - 1]) / ds;
                        if (slope > maxTaperSlope)
                        {
                            maxTaperSlope = slope;
                            locTaper = edge.Id;
                        }
                    }
                }
                edgeArcs[eIdx] = arcs;
                edgeTotalLen[eIdx] = total;
                edgeMin[eIdx] = eMin;
                edgeMax[eIdx] = eMax;
                chunkMins[eIdx] = cMins;
                chunkMaxs[eIdx] = cMaxs;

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

                    float rTop = section.Radius(rFluid, Vector3.UnitZ, tangent, endFade) + wall;
                    maxTotalHeight = MathF.Max(maxTotalHeight, center.Z + rTop);

                    if (includeInnerOuterXY)
                    {
                        float rCenterXY = MathF.Sqrt(center.X * center.X + center.Y * center.Y);
                        if (rCenterXY > 1e-4f)
                        {
                            Vector3 radialDirXY = new(center.X / rCenterXY, center.Y / rCenterXY, 0f);
                            float rOutward = section.Radius(rFluid, radialDirXY, tangent, endFade) + wall;
                            float rInward = section.Radius(rFluid, -radialDirXY, tangent, endFade) + wall;
                            minInnerRadius = MathF.Min(minInnerRadius, rCenterXY - rInward);
                            maxOuterRadius = MathF.Max(maxOuterRadius, rCenterXY + rOutward);
                        }
                    }

                    minBoltClearance = MathF.Min(minBoltClearance, ComputeBoltClearance(
                        center, tangent, rFluid, wall, section, endFade, targets));
                    float capsuleClr = ComputeObstacleClearance(
                        center, tangent, rFluid, wall, section, endFade, sdf.RawCapsules);
                    if (capsuleClr < minObstacleClearance)
                    {
                        minObstacleClearance = capsuleClr;
                        locObs = edge.Id;
                    }

                    float rInletAxis = ComputeInletAxisDistance(center);
                    if (rInletAxis > 4.0f || center.X < -85.0f)
                    {
                        bool inCoaxialRoot = edge.Id == 0 && rInletAxis <= 4.0f;
                        if (!inCoaxialRoot)
                        {
                            float rBackX = section.Radius(rFluid, -Vector3.UnitX, tangent, endFade) + wall;
                            float hexClearance = (center.X - rBackX) - StatorCoolingRingConstants.HexBackXMm;
                            if (hexClearance < minObstacleClearance)
                            {
                                minObstacleClearance = hexClearance;
                                locObs = edge.Id;
                            }
                        }
                    }
                }

                // Curvature radius ratio R_c / (2 * r_e) measured over diameter-scaled arc window w = clamp(0.4 * D, 1.5, 3.0)
                float refDiameter = 2.0f * MathF.Max(0.5f, edge.MurrayRadiusMm);
                if (total > 2.0f)
                {
                    float wArc = MathF.Min(0.40f * total, Math.Clamp(0.40f * refDiameter, 1.5f, 3.0f));
                    for (int k = 1; k < n - 1; k++)
                    {
                        float sCur = arcs[k];
                        if (sCur < wArc || total - sCur < wArc)
                            continue;

                        Vector3 pLeft = SamplePointAtArcLength(pts, arcs, sCur - wArc);
                        Vector3 pRight = SamplePointAtArcLength(pts, arcs, sCur + wArc);
                        float rc = ComputeDiscreteCircumradius(pLeft, pts[k], pRight);
                        if (float.IsFinite(rc) && rc < 1e4f)
                        {
                            float ratio = rc / refDiameter;
                            if (ratio < minBendRadiusRatio)
                            {
                                minBendRadiusRatio = ratio;
                                locBendEdge = edge.Id;
                                locBendArc = sCur;
                                locBendJunction = -1;
                            }
                        }
                    }
                }
            }

            // Bifurcation Y-angles, junction turn angles, and arc-windowed junction transition curvature across all Bifurcation nodes
            int bifCount = 0;
            foreach (VascularTreeNode node in tree.Nodes)
            {
                if (node.Kind != VascularTreeNodeKind.Bifurcation || node.ChildEdgeIds.Count < 2)
                    continue;

                VascularTreeEdge? pe = node.ParentEdgeId >= 0 ? tree.Edges[node.ParentEdgeId] : null;
                float parentR = pe != null ? pe.MurrayRadiusMm : targets.InletRadiusMm;
                Vector3 tIn = pe != null ? EstimateFinalEdgeDirection(pe.Points) : Vector3.UnitX;

                VascularTreeEdge c1 = tree.Edges[node.ChildEdgeIds[0]];
                VascularTreeEdge c2 = tree.Edges[node.ChildEdgeIds[1]];

                // Measure true local tangent T(deltaS) strictly BEFORE the terminal landing arc
                bool isTerm1 = tree.Nodes[c1.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                bool isTerm2 = tree.Nodes[c2.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                float lLand = 0.5f * MathF.PI * sdf.RLandMm;
                float deltaS1 = isTerm1
                    ? MathF.Min(MathF.Max(2.0f * parentR, 6.0f), MathF.Max(3.0f, edgeTotalLen[c1.Id] - lLand - 2.0f))
                    : MathF.Min(0.45f * edgeTotalLen[c1.Id], MathF.Max(2.0f * parentR, 6.0f));
                float deltaS2 = isTerm2
                    ? MathF.Min(MathF.Max(2.0f * parentR, 6.0f), MathF.Max(3.0f, edgeTotalLen[c2.Id] - lLand - 2.0f))
                    : MathF.Min(0.45f * edgeTotalLen[c2.Id], MathF.Max(2.0f * parentR, 6.0f));

                Vector3 tExit1 = EstimateDirectionAtArcLength(c1.Points, edgeArcs[c1.Id], deltaS1);
                Vector3 tExit2 = EstimateDirectionAtArcLength(c2.Points, edgeArcs[c2.Id], deltaS2);

                float angleDeg = MathF.Acos(Math.Clamp(Vector3.Dot(tExit1, tExit2), -1f, 1f)) * RadToDeg;
                if (angleDeg < minBifAngleDeg) { minBifAngleDeg = angleDeg; locMinBif = node.Id; }
                if (angleDeg > maxBifAngleDeg) { maxBifAngleDeg = angleDeg; locMaxBif = node.Id; }

                float turn1Deg = MathF.Acos(Math.Clamp(Vector3.Dot(tIn, tExit1), -1f, 1f)) * RadToDeg;
                float turn2Deg = MathF.Acos(Math.Clamp(Vector3.Dot(tIn, tExit2), -1f, 1f)) * RadToDeg;
                float turnMax = MathF.Max(turn1Deg, turn2Deg);
                if (turnMax > maxJunctionTurnAngleDeg) { maxJunctionTurnAngleDeg = turnMax; locTurn = node.Id; }

                if (pe != null && pe.Points.Count >= 2 && edgeTotalLen[pe.Id] > 1.5f)
                {
                    for (int ci = 0; ci < node.ChildEdgeIds.Count; ci++)
                    {
                        VascularTreeEdge ce = tree.Edges[node.ChildEdgeIds[ci]];
                        if (ce.Points.Count >= 2 && edgeTotalLen[ce.Id] > 1.5f)
                        {
                            float wJ = MathF.Min(
                                0.45f * MathF.Min(edgeTotalLen[pe.Id], edgeTotalLen[ce.Id]),
                                Math.Clamp(0.40f * (2.0f * MathF.Max(0.5f, ce.MurrayRadiusMm)), 1.5f, 3.0f));
                            Vector3 pPrevW = SamplePointAtArcLength(pe.Points, edgeArcs[pe.Id], edgeTotalLen[pe.Id] - wJ);
                            Vector3 pNextW = SamplePointAtArcLength(ce.Points, edgeArcs[ce.Id], wJ);
                            float rcJ = ComputeDiscreteCircumradius(pPrevW, node.Position, pNextW);
                            if (float.IsFinite(rcJ) && rcJ < 1e4f)
                            {
                                float ratioJ = rcJ / (2.0f * MathF.Max(0.5f, ce.MurrayRadiusMm));
                                if (ratioJ < minBendRadiusRatio)
                                {
                                    minBendRadiusRatio = ratioJ;
                                    locBendEdge = ce.Id;
                                    locBendArc = 0f;
                                    locBendJunction = node.Id;
                                }
                            }
                        }
                    }
                }

                bifCount++;
            }
            if (bifCount == 0)
            {
                minBifAngleDeg = 0f;
                maxBifAngleDeg = 0f;
            }
            if (minBendRadiusRatio > 1e5f)
                minBendRadiusRatio = 10.0f;

            // Normalized tortuosity across all 12 derived paths & depth-invariant per-edge excess turn angle (<= 150 deg)
            float maxNormalizedTortuosity = 0f;
            float maxExcessTurnAngleDeg = 0f;
            var compensatedOutlet = new bool[PathCount];
            if (network.Paths.Count > 0)
            {
                Vector3 inletRoot = new(StatorCoolingRingConstants.DefaultInletSplitXMm, 0f, StatorCoolingRingConstants.DefaultInletZMm);
                Vector3 splitPos = tree.Nodes.Count > 1 ? tree.Nodes[1].Position : new Vector3(-86.2f, 0f, StatorCoolingRingConstants.DefaultInletZMm);
                float dRootSplit = Vector3.Distance(inletRoot, splitPos);
                float rSplit = MathF.Sqrt(splitPos.X * splitPos.X + splitPos.Y * splitPos.Y);
                float rAvgGeo = 0.5f * (rSplit + targets.PitchCircleRadiusMm);
                float drGeo = rSplit - targets.PitchCircleRadiusMm;
                float dzGeo = splitPos.Z - StatorCoolingRingConstants.OutletKneeZMm;

                int pathCount = network.Paths.Count;
                var geoLens = new float[pathCount];
                float maxGeoLen = 1.0f;

                for (int pi = 0; pi < pathCount; pi++)
                {
                    VascularPath vp = network.Paths[pi];
                    float normRad = NormalizeAngleSignedDeg(vp.OutletAngleDeg) * DegToRad;
                    float angFromInlet = vp.IsUpperSide ? (MathF.PI - normRad) : (normRad + MathF.PI);
                    if (angFromInlet < 0f) angFromInlet += 2.0f * MathF.PI;

                    float arcLen = rAvgGeo * angFromInlet;
                    float gLen = dRootSplit + MathF.Sqrt(arcLen * arcLen + drGeo * drGeo + dzGeo * dzGeo);
                    geoLens[pi] = MathF.Max(1.0f, gLen);
                    if (geoLens[pi] > maxGeoLen) maxGeoLen = geoLens[pi];
                }

                for (int pi = 0; pi < pathCount; pi++)
                {
                    VascularPath vp = network.Paths[pi];
                    float pathLen = ComputePolylineLength(vp.Points);
                    float tau = pathLen / geoLens[pi];
                    float tauMax = p.PathBalanceWeight <= 0.01f
                        ? 1.38f
                        : MathF.Max(1.38f, MathF.Min(2.20f, 1.15f * maxGeoLen / geoLens[pi]));
                    maxNormalizedTortuosity = MathF.Max(maxNormalizedTortuosity, tau / tauMax);

                    if (p.PathBalanceWeight > 0.01f && tauMax > 1.381f && vp.OutletIndex >= 0 && vp.OutletIndex < PathCount)
                        compensatedOutlet[vp.OutletIndex] = true;
                }
            }

            // Depth-invariant per-edge excess turn angle (AP 4.4-ready): max over all uncompensated single edges
            for (int eIdx = 0; eIdx < edgeCount; eIdx++)
            {
                VascularTreeEdge e = tree.Edges[eIdx];
                if (e.IsBridgeEdge || e.Points.Count < 4) continue;
                VascularTreeNode childNode = tree.Nodes[e.ChildNodeId];
                if (childNode.Kind == VascularTreeNodeKind.OutletTerminal &&
                    childNode.OutletIndex >= 0 && childNode.OutletIndex < PathCount &&
                    compensatedOutlet[childNode.OutletIndex])
                    continue;

                float edgeTurnDeg = ComputeTotalTurningAngleDeg(e.Points);
                Vector3 tStart = EstimateInitialEdgeDirection(e.Points);
                Vector3 tEnd = EstimateFinalEdgeDirection(e.Points);
                float endTanMinDeg = MathF.Acos(Math.Clamp(Vector3.Dot(tStart, tEnd), -1f, 1f)) * RadToDeg;

                float edgeReqClear = e.MurrayRadiusMm + EvaluateLocalWallThicknessMm(e.MurrayRadiusMm, targets);
                var coarseEdge = SubsamplePolylineByArc(e.Points, 6.0f);
                var pulledEdge = StringPullPolyline(coarseEdge, edgeReqClear, targets, sdf);
                float pulledTurnDeg = ComputeTotalTurningAngleDeg(pulledEdge);

                float edgeBaselineDeg = MathF.Max(endTanMinDeg, pulledTurnDeg);
                float edgeExcessDeg = MathF.Max(0f, edgeTurnDeg - edgeBaselineDeg);
                if (edgeExcessDeg > maxExcessTurnAngleDeg)
                {
                    maxExcessTurnAngleDeg = edgeExcessDeg;
                    locExTurn = e.Id;
                }
            }

            // Self-intersection, unintended cross/merge, and anti-sliver evaluation directly on VascularTree.Edges with AABB + chunk culling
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
                float selfPad = 2.0f * ea.MurrayRadiusMm + 2.5f;
                int chunksA = chunkMins[i].Length;

                // Same-edge arc-length-filtered self-collision (chunk AABB culled)
                for (int ca = 0; ca < chunksA; ca++)
                {
                    int saStart = ca * ChunkSize;
                    int saEnd = Math.Min(na - 1, saStart + ChunkSize);
                    for (int cb = ca; cb < chunksA; cb++)
                    {
                        if (cb > ca && !AabbOverlaps(chunkMins[i][ca], chunkMaxs[i][ca], chunkMins[i][cb], chunkMaxs[i][cb], selfPad))
                            continue;

                        int sbStart = cb * ChunkSize;
                        int sbEnd = Math.Min(na - 1, sbStart + ChunkSize);

                        for (int sa = saStart; sa < saEnd; sa++)
                        {
                            float ra = 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]);
                            float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                            Vector3 a0 = ea.Points[sa], a1 = ea.Points[sa + 1];
                            Vector3 midA = 0.5f * (a0 + a1);
                            float halfLenA = 0.5f * Vector3.Distance(a0, a1);

                            int sbFirst = Math.Max(sbStart, sa + 2);
                            for (int sb = sbFirst; sb < sbEnd; sb++)
                            {
                                float arcB = 0.5f * (edgeArcs[i][sb] + edgeArcs[i][sb + 1]);
                                if (arcB - arcA <= minBendArcThresh)
                                    continue;

                                Vector3 b0 = ea.Points[sb], b1 = ea.Points[sb + 1];
                                float halfSum = halfLenA + 0.5f * Vector3.Distance(b0, b1) + selfPad;
                                if (Vector3.DistanceSquared(midA, 0.5f * (b0 + b1)) > halfSum * halfSum)
                                    continue;

                                float d = SegmentToSegmentDistance(a0, a1, b0, b1, out _, out _);
                                float rb = 0.5f * (ea.Radii[sb] + ea.Radii[sb + 1]);
                                float fluidGap = d - ra - rb;
                                if (fluidGap < 0.0f)
                                {
                                    selfIntersectionCount++;
                                    if (locGapA < 0) { locGapA = ea.Id; locGapB = ea.Id; }
                                }
                                else if (fluidGap < limits.MinUnbundledGapMm)
                                {
                                    sliverGapCount++;
                                    if (fluidGap < minSliverGap) { minSliverGap = fluidGap; locGapA = ea.Id; locGapB = ea.Id; }
                                }
                                else
                                {
                                    minPositiveUnbundledGap = MathF.Min(minPositiveUnbundledGap, fluidGap);
                                }
                            }
                        }
                    }
                }

                // Pairwise distinct edges (edge AABB + chunk AABB culled)
                float wallA = EvaluateLocalWallThicknessMm(ea.MurrayRadiusMm, targets);
                for (int j = i + 1; j < edgeCount; j++)
                {
                    VascularTreeEdge eb = tree.Edges[j];
                    int nb = eb.Points.Count;
                    float pairPad = ea.MurrayRadiusMm + eb.MurrayRadiusMm + 2.5f;

                    if (!AabbOverlaps(edgeMin[i], edgeMax[i], edgeMin[j], edgeMax[j], pairPad))
                        continue;

                    bool shareParent = ea.ParentNodeId == eb.ParentNodeId;
                    bool parentChildAB = ea.ChildNodeId == eb.ParentNodeId;
                    bool parentChildBA = eb.ChildNodeId == ea.ParentNodeId;
                    bool shareChild = ea.ChildNodeId == eb.ChildNodeId;
                    bool isBridgePair = ea.IsBridgeEdge || eb.IsBridgeEdge;

                    float crotchLen = 0f;
                    if (shareParent)
                    {
                        float wallB = EvaluateLocalWallThicknessMm(eb.MurrayRadiusMm, targets);
                        float rMinEff = p.MinBendRadiusRatio * 2.0f * MathF.Min(ea.MurrayRadiusMm, eb.MurrayRadiusMm);
                        float rSum = ea.MurrayRadiusMm + eb.MurrayRadiusMm;
                        float rtSum = rSum + wallA + wallB;
                        crotchLen = MathF.Max(2.5f * rSum, 1.25f * MathF.Sqrt(2.0f * rMinEff * rtSum));
                    }

                    float parentChildThreshAB = parentChildAB
                        ? MathF.PI * MathF.Max(ea.MurrayRadiusMm + wallA, 5.0f)
                        : 0f;
                    float parentChildThreshBA = parentChildBA
                        ? MathF.PI * MathF.Max(eb.MurrayRadiusMm + EvaluateLocalWallThicknessMm(eb.MurrayRadiusMm, targets), 5.0f)
                        : 0f;

                    bool pairCrossed = false;
                    int chunksB = chunkMins[j].Length;

                    for (int ca = 0; ca < chunksA; ca++)
                    {
                        int saStart = ca * ChunkSize;
                        int saEnd = Math.Min(na - 1, saStart + ChunkSize);
                        for (int cb = 0; cb < chunksB; cb++)
                        {
                            if (!AabbOverlaps(chunkMins[i][ca], chunkMaxs[i][ca], chunkMins[j][cb], chunkMaxs[j][cb], pairPad))
                                continue;

                            int sbStart = cb * ChunkSize;
                            int sbEnd = Math.Min(nb - 1, sbStart + ChunkSize);

                            for (int sa = saStart; sa < saEnd; sa++)
                            {
                                float arcA = 0.5f * (edgeArcs[i][sa] + edgeArcs[i][sa + 1]);
                                float distFromParentA = arcA;
                                float distFromChildA = edgeTotalLen[i] - arcA;
                                float ra = 0.5f * (ea.Radii[sa] + ea.Radii[sa + 1]);
                                Vector3 a0 = ea.Points[sa], a1 = ea.Points[sa + 1];
                                Vector3 midA = 0.5f * (a0 + a1);
                                float halfLenA = 0.5f * Vector3.Distance(a0, a1);

                                for (int sb = sbStart; sb < sbEnd; sb++)
                                {
                                    float arcB = 0.5f * (edgeArcs[j][sb] + edgeArcs[j][sb + 1]);
                                    float distFromParentB = arcB;
                                    float distFromChildB = edgeTotalLen[j] - arcB;

                                    if (shareParent && MathF.Max(distFromParentA, distFromParentB) <= crotchLen)
                                        continue;
                                    if (shareChild && MathF.Max(distFromChildA, distFromChildB) <= 10.0f)
                                        continue;
                                    if (parentChildAB && (distFromChildA + distFromParentB) <= parentChildThreshAB)
                                        continue;
                                    if (parentChildBA && (distFromParentA + distFromChildB) <= parentChildThreshBA)
                                        continue;
                                    if (isBridgePair && (ea.ParentNodeId == eb.ChildNodeId || ea.ChildNodeId == eb.ChildNodeId || eb.ParentNodeId == ea.ChildNodeId))
                                        continue;

                                    Vector3 b0 = eb.Points[sb], b1 = eb.Points[sb + 1];
                                    float maxRBound = halfLenA + 0.5f * Vector3.Distance(b0, b1) + pairPad;
                                    if (Vector3.DistanceSquared(midA, 0.5f * (b0 + b1)) > maxRBound * maxRBound)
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
                                            locGapA = ea.Id;
                                            locGapB = eb.Id;
                                        }
                                    }
                                    else if (fluidGap < limits.MinUnbundledGapMm)
                                    {
                                        sliverGapCount++;
                                        if (fluidGap < minSliverGap) { minSliverGap = fluidGap; locGapA = ea.Id; locGapB = eb.Id; }
                                    }
                                    else
                                    {
                                        minPositiveUnbundledGap = MathF.Min(minPositiveUnbundledGap, fluidGap);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            float minUnbundledGap = sliverGapCount > 0 ? minSliverGap : minPositiveUnbundledGap;

            var report = new StatorCoolingRingPackagingReport(
                InnerRadiusMm: minInnerRadius,
                OuterRadiusMm: maxOuterRadius,
                TotalHeightMm: maxTotalHeight,
                MinBoltClearanceMm: minBoltClearance,
                MinObstacleClearanceMm: minObstacleClearance,
                MinBranchRadiusMm: minBranchRadius,
                MinUnbundledGapMm: minUnbundledGap,
                SliverGapCount: sliverGapCount,
                IsFeasible: false,
                SelfIntersectionCount: selfIntersectionCount,
                UnintendedCrossOrMergeCount: unintendedCrossOrMergeCount,
                MinBendRadiusRatio: minBendRadiusRatio,
                MinBifurcationAngleDeg: minBifAngleDeg,
                MaxBifurcationAngleDeg: maxBifAngleDeg,
                MaxJunctionTurnAngleDeg: maxJunctionTurnAngleDeg,
                MaxTaperSlope: maxTaperSlope,
                MaxNormalizedTortuosity: maxNormalizedTortuosity,
                MaxExcessTurnAngleDeg: maxExcessTurnAngleDeg,
                Locations: new VascularDefectLocations(
                    WorstBendEdgeId: locBendEdge,
                    WorstBendArcMm: locBendArc,
                    WorstBendJunctionNodeId: locBendJunction,
                    WorstMaxBifurcationNodeId: locMaxBif,
                    WorstMinBifurcationNodeId: locMinBif,
                    WorstJunctionTurnNodeId: locTurn,
                    WorstExcessTurnEdgeId: locExTurn,
                    WorstGapEdgeA: locGapA,
                    WorstGapEdgeB: locGapB,
                    WorstObstacleEdgeId: locObs,
                    WorstTaperEdgeId: locTaper));
            return report with { IsFeasible = VascularGateEvaluator.AllPassed(VascularGateEvaluator.Evaluate(report, targets, limits)) };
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
                        targets, obstacles, minZAllowed: 6.0f, minBoltClearanceExtra: 1.5f,
                        tree: tree, excludeEdgeA: cand.EdgeA, excludeEdgeB: cand.EdgeB))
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

                        // Precompute obstacle distance (fast AABB pre-cull: all capsules lie in X in [-5,12], Y >= 38, Z <= 19)
                        if (y > 16.0f && x > -28.0f && x < 34.0f && z < 40.0f)
                        {
                            float minCap = float.MaxValue;
                            for (int c = 0; c < sdf.RawCapsules.Length; c++)
                                minCap = MathF.Min(minCap, DistancePointToSegment(pos, sdf.RawCapsules[c].Start, sdf.RawCapsules[c].End) - sdf.RawCapsules[c].RadiusMm);
                            obsDist[idx] = minCap;
                        }
                        else
                        {
                            obsDist[idx] = 30.0f;
                        }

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

            // 2. ObstacleOverpassBias Z-anisotropy near HV/Sensor capsules ONLY (no artificial target-height penalty)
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
                    float zJ = 0.5f * (a.AnchorPos.Z + b.AnchorPos.Z);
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
                // Place bifurcation UPSTREAM of proximal child (toward rootAng) so BOTH children depart forward (<= 55 deg turn!)
                float proxAng = isUpper
                    ? MathF.Max(left.UnwrappedAngleRad, right.UnwrappedAngleRad)
                    : MathF.Min(left.UnwrappedAngleRad, right.UnwrappedAngleRad);
                float jAngle = proxAng + 0.22f * (rootAng - proxAng);
                float jR = Math.Clamp(targets.PitchCircleRadiusMm - 4.0f, targets.MinInnerRadiusMm + 12.0f, targets.BoltCircleRadiusMm - 16.0f);
                float reqBifClear = ComputeMurrayRadius(mergedFlow, p, targets) + EvaluateLocalWallThicknessMm(ComputeMurrayRadius(mergedFlow, p, targets), targets) + 1.5f;
                float jZ = MathF.Max(
                    StatorCoolingRingConstants.DefaultFlangeHeightMm + reqBifClear,
                    0.5f * (left.AnchorPos.Z + right.AnchorPos.Z));
                Vector3 bifPos = ProjectPointToGridClearance(
                    new Vector3(jR * MathF.Cos(jAngle), jR * MathF.Sin(jAngle), jZ),
                    reqBifClear + 1.5f,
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

                    float alphaFactor = MathF.Max(0.60f, 1.787f + 2.65f * (alpha - 0.68f));
                    float wP = MathF.Pow(pe.FlowWeight, alpha) * alphaFactor / MathF.Max(3.0f, dP);
                    float w1 = MathF.Pow(c1.FlowWeight, alpha) / MathF.Max(3.0f, d1);
                    float w2 = MathF.Pow(c2.FlowWeight, alpha) / MathF.Max(3.0f, d2);
                    float wSum = wP + w1 + w2;

                    float nextAng = (wP * angP + w1 * ang1 + w2 * ang2) / wSum;
                    float nextR = (wP * rP + w1 * r1 + w2 * r2) / wSum;
                    float nextZ = (wP * effectivePos[np.Id].Z + w1 * effectivePos[n1.Id].Z + w2 * effectivePos[n2.Id].Z) / wSum;

                    // Mild ObstacleOverpassBias Z nudge near HV/Sensor capsules; on obstacle-free ring sections,
                    // let bifurcations settle naturally near Z_land (~14-16 mm) so terminal departures stay flat (<= 25 deg pitch)!
                    Vector3 prelimPos = new(nextR * MathF.Cos(nextAng), nextR * MathF.Sin(nextAng), nextZ);
                    float minObsDist = float.MaxValue;
                    for (int c = 0; c < sdf.RawCapsules.Length; c++)
                        minObsDist = MathF.Min(minObsDist, DistancePointToSegment(prelimPos, sdf.RawCapsules[c].Start, sdf.RawCapsules[c].End) - sdf.RawCapsules[c].RadiusMm);
                    if (minObsDist < 22.0f)
                    {
                        float wNear = 1.0f - Math.Clamp(minObsDist / 22.0f, 0f, 1f);
                        nextZ += 2.2f * wNear * p.ObstacleOverpassBias;
                    }
                    else
                    {
                        float naturalLowZ = MathF.Max(
                            StatorCoolingRingConstants.DefaultFlangeHeightMm + pe.MurrayRadiusMm + pe.RequiredWallMm + 1.5f,
                            sdf.ZLandMm + 1.0f);
                        nextZ = nextZ + 0.30f * (naturalLowZ - nextZ);
                    }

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

                    // Keep bifurcation strictly UPSTREAM of BOTH children with tangential lead-in (>= 14 mm when space permits)
                    // so terminal branches peel off flat before the vertical landing arc!
                    {
                        float proxChildAng = v.IsUpper ? MathF.Max(ang1, ang2) : MathF.Min(ang1, ang2);
                        float lo = MathF.Min(angP, proxChildAng);
                        float hi = MathF.Max(angP, proxChildAng);
                        bool hasTermChild = n1.Kind == VascularTreeNodeKind.OutletTerminal || n2.Kind == VascularTreeNodeKind.OutletTerminal;
                        float leadRad = hasTermChild ? MathF.Min(MathF.Max(0.12f, 0.22f + 0.14f * (alpha - 0.68f)), 0.35f * (hi - lo)) : 0.02f;
                        if (hi - lo > leadRad + 0.03f)
                        {
                            nextAng = v.IsUpper
                                ? Math.Clamp(nextAng, lo + leadRad, hi - 0.02f)
                                : Math.Clamp(nextAng, lo + 0.02f, hi - leadRad);
                        }
                        else
                        {
                            nextAng = 0.5f * (lo + hi);
                        }
                    }

                    // Keep within smooth ring radial corridor [R_pitch - 6, R_pitch + 5] (prevents radial switchback hairpins!)
                    float reqClear = pe.MurrayRadiusMm + pe.RequiredWallMm + 2.2f;
                    float minAllowedR = MathF.Max(targets.MinInnerRadiusMm + reqClear, targets.PitchCircleRadiusMm - 6.0f);
                    float maxAllowedR = MathF.Min(
                        targets.BoltCircleRadiusMm - targets.BoltKeepOutRadiusMm - targets.MinRequiredBoltClearanceMm - reqClear * 0.6f,
                        targets.PitchCircleRadiusMm + 5.0f);
                    nextR = minAllowedR <= maxAllowedR
                        ? Math.Clamp(nextR, minAllowedR, maxAllowedR)
                        : 0.5f * (minAllowedR + maxAllowedR);

                    float minAllowedZ = StatorCoolingRingConstants.DefaultFlangeHeightMm + reqClear;
                    float maxAllowedZ = targets.MaxTotalHeightMm - reqClear - 1.0f;
                    nextZ = minAllowedZ <= maxAllowedZ
                        ? Math.Clamp(nextZ, minAllowedZ, maxAllowedZ)
                        : 0.5f * (minAllowedZ + maxAllowedZ);

                    Vector3 candidate = new(nextR * MathF.Cos(nextAng), nextR * MathF.Sin(nextAng), nextZ);
                    // Local SDF capacity check: prevent high BranchingAlpha from piling nodes into narrow bottlenecks
                    float localCap = EvaluateMinClearance(candidate, targets, sdf);
                    if (localCap < reqClear + 0.75f)
                        candidate = Vector3.Lerp(effectivePos[nId], candidate, 0.40f);
                    candidate = ProjectPointToGridClearance(candidate, reqClear, p, targets, sdf);

                    // Keep minimum spacing from direct children (bounded at min(R_land + 2.5, 12.0 mm) to prevent inlet pile-up)
                    float minTermPortSep = MathF.Min(sdf.RLandMm + 2.5f, 12.0f);
                    float childSep1 = n1.Kind == VascularTreeNodeKind.OutletTerminal
                        ? MathF.Max(minTermPortSep, 9.0f)
                        : MathF.Max(9.0f, 1.25f * (pe.MurrayRadiusMm + pe.RequiredWallMm + c1.MurrayRadiusMm + c1.RequiredWallMm) + 2.5f);
                    float childSep2 = n2.Kind == VascularTreeNodeKind.OutletTerminal
                        ? MathF.Max(minTermPortSep, 9.0f)
                        : MathF.Max(9.0f, 1.25f * (pe.MurrayRadiusMm + pe.RequiredWallMm + c2.MurrayRadiusMm + c2.RequiredWallMm) + 2.5f);
                    if (Vector3.Distance(candidate, effectivePos[n1.Id]) < childSep1 || Vector3.Distance(candidate, effectivePos[n2.Id]) < childSep2)
                        candidate = Vector3.Lerp(effectivePos[nId], candidate, 0.35f);

                    // Upstream junction-turn guard: if either child vector deviates > 52 deg from incoming parent vector,
                    // pull the bifurcation node upstream toward parent (prevents T-junctions / backward turns)
                    Vector3 vParent = candidate - effectivePos[np.Id];
                    Vector3 vChild1 = effectivePos[n1.Id] - candidate;
                    Vector3 vChild2 = effectivePos[n2.Id] - candidate;
                    if (vParent.LengthSquared() > 4.0f && vChild1.LengthSquared() > 4.0f && vChild2.LengthSquared() > 4.0f)
                    {
                        Vector3 dPar = Vector3.Normalize(vParent);
                        Vector3 dCh1 = Vector3.Normalize(vChild1);
                        Vector3 dCh2 = Vector3.Normalize(vChild2);
                        float turn1Deg = MathF.Acos(Math.Clamp(Vector3.Dot(dPar, dCh1), -1f, 1f)) * RadToDeg;
                        float turn2Deg = MathF.Acos(Math.Clamp(Vector3.Dot(dPar, dCh2), -1f, 1f)) * RadToDeg;
                        if (turn1Deg > 52.0f || turn2Deg > 52.0f)
                        {
                            float excess = Math.Clamp((MathF.Max(turn1Deg, turn2Deg) - 52.0f) / 60.0f, 0.08f, 0.35f);
                            candidate = Vector3.Lerp(candidate, effectivePos[np.Id], excess);
                            candidate = ProjectPointToGridClearance(candidate, reqClear, p, targets, sdf);
                        }
                    }

                    float cAng = MathF.Atan2(candidate.Y, candidate.X);
                    if (v.IsUpper && cAng < splitAngleRad) cAng += 2.0f * MathF.PI;
                    if (!v.IsUpper && cAng > splitAngleRad) cAng -= 2.0f * MathF.PI;

                    effectivePos[nId] = Vector3.Lerp(effectivePos[nId], candidate, 0.55f);
                    v.Position = effectivePos[nId];
                    v.UnwrappedAngleRad = cAng;
                }

                // Capacity- & spacing-aware pairwise bifurcation separation + inlet/outlet separation
                for (int i = 1; i < nodes.Count; i++)
                {
                    MutableNode ni = nodes[i];
                    if (ni.Kind != VascularTreeNodeKind.Bifurcation) continue;
                    float ri = ni.ParentEdgeId >= 0 ? edges[ni.ParentEdgeId].MurrayRadiusMm : targets.InletRadiusMm;
                    float ti = ni.ParentEdgeId >= 0 ? edges[ni.ParentEdgeId].RequiredWallMm : EvaluateLocalWallThicknessMm(ri, targets);

                    for (int j = i + 1; j < nodes.Count; j++)
                    {
                        MutableNode nj = nodes[j];
                        if (nj.Kind != VascularTreeNodeKind.Bifurcation) continue;
                        float rj = nj.ParentEdgeId >= 0 ? edges[nj.ParentEdgeId].MurrayRadiusMm : targets.InletRadiusMm;
                        float tj = nj.ParentEdgeId >= 0 ? edges[nj.ParentEdgeId].RequiredWallMm : EvaluateLocalWallThicknessMm(rj, targets);

                        float minSep = 1.25f * (ri + rj + ti + tj) + 2.5f;
                        Vector3 diff = effectivePos[j] - effectivePos[i];
                        float dist = diff.Length();
                        if (dist < minSep)
                        {
                            // Separate primarily tangentially along the ring (prevents radial switchback hairpins!)
                            Vector3 midPos = 0.5f * (effectivePos[i] + effectivePos[j]);
                            float midR = MathF.Sqrt(midPos.X * midPos.X + midPos.Y * midPos.Y);
                            Vector3 radialUnit = midR > 1e-4f ? new Vector3(midPos.X / midR, midPos.Y / midR, 0f) : Vector3.UnitX;
                            Vector3 dir = dist > 1e-4f
                                ? diff / dist
                                : Vector3.Normalize(new Vector3(-midPos.Y, midPos.X, 0f));
                            // Damp both radial and Z components of separation so nodes slide tangentially along the ring
                            float radComp = Vector3.Dot(dir, radialUnit);
                            dir -= 0.75f * radComp * radialUnit;
                            dir.Z *= 0.20f;
                            float dLen = dir.Length();
                            dir = dLen > 1e-4f ? dir / dLen : Vector3.Normalize(new Vector3(-midPos.Y, midPos.X, 0f));
                            float push = minSep - dist;
                            if (i == 1)
                            {
                                effectivePos[j] = ProjectPointToGridClearance(effectivePos[j] + push * dir, rj + tj + 1.8f, p, targets, sdf);
                                nj.Position = effectivePos[j];
                            }
                            else
                            {
                                effectivePos[i] = ProjectPointToGridClearance(effectivePos[i] - 0.5f * push * dir, ri + ti + 1.8f, p, targets, sdf);
                                effectivePos[j] = ProjectPointToGridClearance(effectivePos[j] + 0.5f * push * dir, rj + tj + 1.8f, p, targets, sdf);
                                ni.Position = effectivePos[i];
                                nj.Position = effectivePos[j];
                            }
                        }
                    }

                    // Keep internal bifurcations clear of InletRoot (node 0) and all OutletTerminals
                    if (i >= 2)
                    {
                        float minRootSep = 1.25f * (ri + ti + targets.InletRadiusMm + EvaluateLocalWallThicknessMm(targets.InletRadiusMm, targets)) + 2.5f;
                        Vector3 dRoot = effectivePos[i] - effectivePos[0];
                        float lenRoot = dRoot.Length();
                        if (lenRoot < minRootSep && lenRoot > 1e-4f)
                        {
                            effectivePos[i] = ProjectPointToGridClearance(effectivePos[0] + (dRoot / lenRoot) * minRootSep, ri + ti + 1.8f, p, targets, sdf);
                            ni.Position = effectivePos[i];
                        }

                        float minTermSep = MathF.Min(sdf.RLandMm + 2.5f, 12.0f);
                        for (int tId = 0; tId < nodes.Count; tId++)
                        {
                            if (nodes[tId].Kind != VascularTreeNodeKind.OutletTerminal) continue;
                            Vector3 dTerm = effectivePos[i] - effectivePos[tId];
                            float lenTerm = dTerm.Length();
                            if (lenTerm < minTermSep && lenTerm > 1e-4f)
                            {
                                effectivePos[i] = ProjectPointToGridClearance(effectivePos[tId] + (dTerm / lenTerm) * minTermSep, ri + ti + 1.8f, p, targets, sdf);
                                ni.Position = effectivePos[i];
                            }
                        }

                        // Enforce side discipline near inlet so Upper and Lower trunks can NEVER cross over each other
                        if (effectivePos[i].X < -40.0f)
                        {
                            if (ni.IsUpper && effectivePos[i].Y < 8.0f) effectivePos[i].Y = 8.0f;
                            if (!ni.IsUpper && effectivePos[i].Y > -8.0f) effectivePos[i].Y = -8.0f;
                            effectivePos[i] = ProjectPointToGridClearance(effectivePos[i], ri + ti + 1.8f, p, targets, sdf);
                            ni.Position = effectivePos[i];
                        }

                        // Hard monotonicity projection after pairwise separation: bifurcation must NEVER sit downstream
                        // of its nearest child port (prevents LowAlpha overshoot & backward hooks!)
                        float updatedAng = MathF.Atan2(effectivePos[i].Y, effectivePos[i].X);
                        if (ni.IsUpper && updatedAng < splitAngleRad) updatedAng += 2.0f * MathF.PI;
                        if (!ni.IsUpper && updatedAng > splitAngleRad) updatedAng -= 2.0f * MathF.PI;
                        if (ni.ParentEdgeId >= 0 && ni.ChildEdgeIds.Count >= 2)
                        {
                            MutableNode np = nodes[edges[ni.ParentEdgeId].ParentNodeId];
                            MutableNode nc1 = nodes[edges[ni.ChildEdgeIds[0]].ChildNodeId];
                            MutableNode nc2 = nodes[edges[ni.ChildEdgeIds[1]].ChildNodeId];
                            float angP = np.Id == 1 ? (ni.IsUpper ? MathF.PI : -MathF.PI) : np.UnwrappedAngleRad;
                            float proxChild = ni.IsUpper
                                ? MathF.Max(nc1.UnwrappedAngleRad, nc2.UnwrappedAngleRad)
                                : MathF.Min(nc1.UnwrappedAngleRad, nc2.UnwrappedAngleRad);
                            float loA = MathF.Min(angP, proxChild);
                            float hiA = MathF.Max(angP, proxChild);
                            float clampedAng = hiA - loA > 0.04f
                                ? Math.Clamp(updatedAng, loA + 0.02f, hiA - 0.02f)
                                : 0.5f * (loA + hiA);
                            if (MathF.Abs(clampedAng - updatedAng) > 1e-3f)
                            {
                                float curR = MathF.Sqrt(effectivePos[i].X * effectivePos[i].X + effectivePos[i].Y * effectivePos[i].Y);
                                effectivePos[i] = ProjectPointToGridClearance(
                                    new Vector3(curR * MathF.Cos(clampedAng), curR * MathF.Sin(clampedAng), effectivePos[i].Z),
                                    ri + ti + 1.8f, p, targets, sdf);
                                ni.Position = effectivePos[i];
                                updatedAng = clampedAng;
                            }
                        }
                        ni.UnwrappedAngleRad = updatedAng;
                    }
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

        private static void InitializeEdgeRadiiAndFades(
            MutableEdge edge,
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingTargets targets)
        {
            int n = edge.Points.Count;
            edge.Radii.Clear();
            edge.EndCircularFades.Clear();
            if (n == 0) return;

            var arcs = new float[n];
            float totalLen = 0f;
            for (int k = 1; k < n; k++)
            {
                totalLen += Vector3.Distance(edge.Points[k], edge.Points[k - 1]);
                arcs[k] = totalLen;
            }
            float safeLen = MathF.Max(1e-3f, totalLen);

            MutableNode parent = nodes[edge.ParentNodeId];
            MutableNode child = nodes[edge.ChildNodeId];
            bool isRootEdge = parent.Kind == VascularTreeNodeKind.InletRoot;
            bool isBifChild = parent.Kind == VascularTreeNodeKind.Bifurcation && parent.ParentEdgeId >= 0;
            bool isTerminalEdge = child.Kind == VascularTreeNodeKind.OutletTerminal;

            float rNom = edge.MurrayRadiusMm;
            float rParentTarget = isRootEdge
                ? targets.InletRadiusMm
                : isBifChild
                    ? edges[parent.ParentEdgeId].MurrayRadiusMm
                    : rNom;

            // SmoothStep taper with guaranteed max |dr/ds| <= 0.35 (1.5 * |dr| / L_taper <= 0.335)
            float lStartTaper = (isRootEdge || isBifChild)
                ? MathF.Min(0.85f * safeLen, MathF.Max(1.8f * rNom, (1.5f / VascularQualityLimits.Default.TargetMaxTaperSlope) * MathF.Abs(rParentTarget - rNom)))
                : 0f;
            float maxStartDelta = (VascularQualityLimits.Default.TargetMaxTaperSlope / 1.5f) * lStartTaper;
            float rStart = rNom + Math.Clamp(rParentTarget - rNom, -maxStartDelta, maxStartDelta);

            float rEndTarget = isTerminalEdge ? targets.OutletRadiusMm : rNom;
            float lEndTaper = isTerminalEdge
                ? MathF.Min(0.45f * safeLen, MathF.Max(1.8f * rEndTarget, (1.5f / VascularQualityLimits.Default.TargetMaxTaperSlope) * MathF.Abs(rNom - rEndTarget)))
                : 0f;
            if (lStartTaper + lEndTaper > 0.95f * safeLen && lStartTaper + lEndTaper > 1e-4f)
            {
                float scale = (0.95f * safeLen) / (lStartTaper + lEndTaper);
                lStartTaper *= scale;
                lEndTaper *= scale;
                maxStartDelta = (VascularQualityLimits.Default.TargetMaxTaperSlope / 1.5f) * lStartTaper;
                rStart = rNom + Math.Clamp(rParentTarget - rNom, -maxStartDelta, maxStartDelta);
            }
            float maxEndDelta = (VascularQualityLimits.Default.TargetMaxTaperSlope / 1.5f) * lEndTaper;
            float rEnd = rNom + Math.Clamp(rEndTarget - rNom, -maxEndDelta, maxEndDelta);

            for (int k = 0; k < n; k++)
            {
                float s = arcs[k];
                float u = s / safeLen;
                float r = rNom;

                if (lStartTaper > 1e-4f && s < lStartTaper)
                {
                    float tIn = SmoothStep(s / lStartTaper);
                    r = rStart + tIn * (rNom - rStart);
                }
                if (lEndTaper > 1e-4f && s > safeLen - lEndTaper)
                {
                    float tOut = SmoothStep((s - (safeLen - lEndTaper)) / lEndTaper);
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
            bool inOutletLandingFunnel = false;
            if (gradAx.Z > 0.5f && pos.Z <= sdf.ZLandMm + 1.0f)
            {
                for (int o = 0; o < sdf.OutletXY.Length; o++)
                {
                    float dx = pos.X - sdf.OutletXY[o].X;
                    float dy = pos.Y - sdf.OutletXY[o].Y;
                    if (dx * dx + dy * dy <= 7.5f * 7.5f)
                    {
                        inOutletLandingFunnel = true;
                        break;
                    }
                }
            }
            if (!inOutletLandingFunnel)
            {
                float envAx = EvaluateTeardropCrossSectionRadius(rFluid, p.CrossSectionAspect, -gradAx, tan, fade) + wall;
                if (dAx < envAx + margin)
                    pos += damp * ((envAx + margin) - dAx) * gradAx;
            }
            else if (pos.Z < StatorCoolingRingConstants.OutletKneeZMm)
            {
                pos.Z = StatorCoolingRingConstants.OutletKneeZMm;
            }

            if (!clampWallsOnly)
            {
                // Extra +0.35 mm PBD buffer around bolts/HV capsules so C2 spline resampling clears them smoothly
                float obsMargin = margin >= 0.50f ? MathF.Min(margin, 0.75f) + 0.35f : margin;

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
            ComputeTreeHydraulicsCore(nodes, edges, p, targets, out outletLengths, out outletResistances);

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

                // Guarantee Lipschitz taper slope |dr/ds| <= 0.34 after hydraulic balance adjustment
                float MaxSlope = VascularQualityLimits.Default.TargetMaxTaperSlope;
                for (int pass = 0; pass < 2; pass++)
                {
                    for (int k = 1; k < n - 1; k++)
                    {
                        float ds = Vector3.Distance(edge.Points[k], edge.Points[k - 1]);
                        float maxStep = MaxSlope * ds;
                        edge.Radii[k] = Math.Clamp(edge.Radii[k], edge.Radii[k - 1] - maxStep, edge.Radii[k - 1] + maxStep);
                    }
                    for (int k = n - 2; k >= 1; k--)
                    {
                        float ds = Vector3.Distance(edge.Points[k + 1], edge.Points[k]);
                        float maxStep = MaxSlope * ds;
                        edge.Radii[k] = Math.Clamp(edge.Radii[k], edge.Radii[k + 1] - maxStep, edge.Radii[k + 1] + maxStep);
                    }
                }
            }
        }

        /// <summary>Loss-coefficient scale of rounded Y junctions (Idelchik ch. 7, simplified; calibrate with CFD, plan B9/B12).</summary>
        public const float BranchLossScale = 0.8f;

        /// <summary>
        /// Area factor <c>A/(π r²)</c> and hydraulic-diameter factor <c>D_h/(2r)</c> of the active cross-section
        /// for a channel whose tangent is inclined such that the build-direction projection weight is
        /// <paramref name="horizWeight"/> (0 = vertical channel, circular; 1 = horizontal channel). 72-point quadrature.
        /// </summary>
        public static (float AreaFactor, float HydraulicDiameterFactor) EvaluateSectionFactors(CrossSectionSpec section, float horizWeight)
        {
            if (section.Profile == CrossSectionProfile.Circular)
                return (1.0f, 1.0f);
            const int N = 72;
            const float r = 1.0f;
            Vector3 tangent = Vector3.Normalize(new Vector3(MathF.Sqrt(MathF.Max(0f, 1f - horizWeight * horizWeight)), 0f, 0f)
                                                + new Vector3(0f, 0f, 0f)) ;
            // tangent with build-direction (+Z) component sqrt(1-hw^2): t = (hw, 0, sqrt(1-hw^2)) in a frame with build = +Z
            Vector3 b = section.BuildDirection;
            Vector3 helper = MathF.Abs(b.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
            Vector3 horiz = Vector3.Normalize(Vector3.Cross(b, helper));
            float hw = Math.Clamp(horizWeight, 0f, 1f);
            tangent = Vector3.Normalize(hw * horiz + MathF.Sqrt(MathF.Max(0f, 1f - hw * hw)) * b);
            Vector3 e1 = Vector3.Normalize(Vector3.Cross(tangent, helper == horiz ? Vector3.UnitZ : helper));
            if (!float.IsFinite(e1.X)) e1 = Vector3.Normalize(Vector3.Cross(tangent, Vector3.UnitY));
            Vector3 e2 = Vector3.Normalize(Vector3.Cross(tangent, e1));
            var rr = new float[N];
            for (int i = 0; i < N; i++)
            {
                float a = 2.0f * MathF.PI * i / N;
                rr[i] = section.Radius(r, MathF.Cos(a) * e1 + MathF.Sin(a) * e2, tangent, 1.0f);
            }
            float area = 0f, perim = 0f, da = 2.0f * MathF.PI / N;
            for (int i = 0; i < N; i++)
            {
                float r0 = rr[i], r1 = rr[(i + 1) % N];
                area += 0.5f * r0 * r1 * MathF.Sin(da);
                float x0 = r0, y0 = 0f, x1 = r1 * MathF.Cos(da), y1 = r1 * MathF.Sin(da);
                perim += MathF.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            }
            float aFactor = area / MathF.PI;
            float dh = 4.0f * area / MathF.Max(1e-6f, perim);
            return (aFactor, dh / 2.0f);
        }

        /// <summary>Branch (separating-flow) loss coefficient with the measured exit turn δ, referenced to the child dynamic pressure.</summary>
        public static float EvaluateBranchLossCoefficient(float velocityRatioChildToParent, float deltaRad)
        {
            float vr = MathF.Max(0f, velocityRatioChildToParent);
            float inv = vr > 1e-4f ? 1.0f / vr : 0f;
            // zeta_child = A [ 1 + (v0/vi)^2 - 2 (v0/vi) cos(delta) ]  (Idelchik, separating flow, rounded)
            return BranchLossScale * MathF.Max(0f, 1.0f + inv * inv - 2.0f * inv * MathF.Cos(deltaRad));
        }

        private static void ComputeTreeHydraulicsCore(
            List<MutableNode> nodes,
            List<MutableEdge> edges,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            out float[] outletLengths,
            out float[] outletDp)
        {
            var edgeDp = new float[edges.Count];
            var edgeLen = new float[edges.Count];
            float qUnitM3S = TotalVolumetricFlowM3S / PathCount;
            CrossSectionSpec section = targets.Section(p);
            Vector3 buildDir = section.BuildDirection;
            var factorTable = new (float A, float D)[5];
            for (int i = 0; i < 5; i++)
                factorTable[i] = EvaluateSectionFactors(section, i / 4.0f);
            (float A, float D) Factors(Vector3 t)
            {
                if (section.Profile == CrossSectionProfile.Circular) return (1f, 1f);
                float c = Math.Clamp(Vector3.Dot(t, buildDir), -1f, 1f);
                float hw = MathF.Sqrt(MathF.Max(0f, 1f - c * c)) * 4.0f;
                int i0 = Math.Min(3, (int)hw);
                float f = hw - i0;
                return (factorTable[i0].A + f * (factorTable[i0 + 1].A - factorTable[i0].A),
                        factorTable[i0].D + f * (factorTable[i0 + 1].D - factorTable[i0].D));
            }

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
                    var (fa, fd) = Factors(EstimateTangent(e.Points, k));
                    float rM = MathF.Max(0.5e-3f, rMidMm * 1e-3f);
                    float area = fa * MathF.PI * rM * rM;
                    float dhM = fd * 2.0f * rM;
                    float vel = qM3S / area;
                    float re = MathF.Max(100.0f, WaterDensityKgM3 * vel * dhM / WaterViscosityPaS);
                    float fBlasius = 0.3164f * MathF.Pow(re, -0.25f);
                    float qDyn = 0.5f * WaterDensityKgM3 * vel * vel;

                    dpFric += fBlasius * (dsM / dhM) * qDyn;

                    if (k < e.Points.Count - 1)
                    {
                        Vector3 tPrev = EstimateTangent(e.Points, k - 1);
                        Vector3 tCurr = EstimateTangent(e.Points, k);
                        float dAlpha = MathF.Acos(Math.Clamp(Vector3.Dot(tPrev, tCurr), -1f, 1f));
                        float rcMm = ComputeDiscreteCircumradius(e.Points[k - 1], e.Points[k], e.Points[k + 1]);
                        float rcOverD = Math.Clamp(rcMm / MathF.Max(1.0f, dhM * 1e3f), 0.6f, 25.0f);
                        float zetaBend = (0.21f / MathF.Sqrt(rcOverD)) * (dAlpha / (0.5f * MathF.PI));
                        dpBend += zetaBend * qDyn;
                    }
                }

                // Branch loss with the measured exit turn (gate definition of the turn window, plan B9)
                float dpY = 0f;
                MutableNode parent = nodes[e.ParentNodeId];
                if (parent.Kind == VascularTreeNodeKind.Bifurcation && parent.ParentEdgeId >= 0 && e.Points.Count >= 2)
                {
                    MutableEdge pe = edges[parent.ParentEdgeId];
                    if (pe.Points.Count >= 2)
                    {
                        Vector3 tParent = EstimateFinalEdgeDirection(pe.Points);
                        var arcs = new float[e.Points.Count];
                        for (int k = 1; k < arcs.Length; k++)
                            arcs[k] = arcs[k - 1] + Vector3.Distance(e.Points[k], e.Points[k - 1]);
                        float ds = MathF.Min(0.45f * arcs[^1], MathF.Max(2.0f * pe.MurrayRadiusMm, 6.0f));
                        Vector3 tChild = EstimateDirectionAtArcLength(e.Points, arcs, ds);
                        float delta = MathF.Acos(Math.Clamp(Vector3.Dot(tParent, tChild), -1f, 1f));
                        float rcM = MathF.Max(0.5e-3f, e.MurrayRadiusMm * 1e-3f);
                        float rpM = MathF.Max(0.5e-3f, pe.MurrayRadiusMm * 1e-3f);
                        float vi = qM3S / (MathF.PI * rcM * rcM);
                        float v0 = pe.FlowWeight * qUnitM3S / (MathF.PI * rpM * rpM);
                        float zetaY = EvaluateBranchLossCoefficient(vi / MathF.Max(1e-9f, v0), delta);
                        dpY = zetaY * 0.5f * WaterDensityKgM3 * vi * vi;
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

        private static float EvaluateMinClearance(
            Vector3 pos,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            float d = sdf.RingKeepIn.EvaluateDistanceAndGradient(pos, out _);
            for (int b = 0; b < sdf.BoltObstacles.Length; b++)
                d = MathF.Min(d, sdf.BoltObstacles[b].EvaluateDistanceAndGradient(pos, out _) - targets.MinRequiredBoltClearanceMm);
            for (int c = 0; c < sdf.CapsuleObstacles.Length; c++)
                d = MathF.Min(d, sdf.CapsuleObstacles[c].EvaluateDistanceAndGradient(pos, out _) - targets.MinRequiredObstacleClearanceMm);
            d = MathF.Min(d, sdf.Sw24Obstacle.EvaluateDistanceAndGradient(pos, out _) - (targets.MinRequiredObstacleClearanceMm + 1.0f));
            return d;
        }

        private static List<Vector3> StringPullPolyline(
            List<Vector3> pts,
            float reqClear,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            if (pts.Count <= 2)
                return pts;

            var pulled = new List<Vector3>(pts.Count) { pts[0] };
            int cur = 0;
            while (cur < pts.Count - 1)
            {
                int next = cur + 1;
                for (int cand = pts.Count - 1; cand > cur + 1; cand--)
                {
                    if (IsChordClear(pts[cur], pts[cand], reqClear, targets, sdf))
                    {
                        next = cand;
                        break;
                    }
                }
                pulled.Add(pts[next]);
                cur = next;
            }
            return pulled;
        }

        private static bool IsChordClear(
            Vector3 a,
            Vector3 b,
            float reqClear,
            StatorCoolingRingTargets targets,
            StatorSdfContext sdf)
        {
            float len = Vector3.Distance(a, b);
            int steps = Math.Max(2, (int)MathF.Ceiling(len / 1.5f));
            for (int s = 1; s < steps; s++)
            {
                float t = s / (float)steps;
                Vector3 pt = Vector3.Lerp(a, b, t);
                if (EvaluateMinClearance(pt, targets, sdf) < reqClear)
                    return false;
            }
            return true;
        }

        private static bool AabbOverlaps(Vector3 minA, Vector3 maxA, Vector3 minB, Vector3 maxB, float pad)
        {
            return !(maxA.X + pad < minB.X || minA.X - pad > maxB.X ||
                     maxA.Y + pad < minB.Y || minA.Y - pad > maxB.Y ||
                     maxA.Z + pad < minB.Z || minA.Z - pad > maxB.Z);
        }

        private static Vector3 EstimateDirectionAtArcLength(IReadOnlyList<Vector3> pts, float[] arcs, float targetArc)
        {
            int n = pts.Count;
            if (n < 2) return Vector3.UnitX;

            int idx = n - 1;
            for (int k = 1; k < n; k++)
            {
                if (arcs[k] >= targetArc)
                {
                    idx = k;
                    break;
                }
            }
            idx = Math.Clamp(idx, 1, n - 1);
            return EstimateTangent(pts, idx);
        }

        private static Vector3 SamplePointAtArcLength(IReadOnlyList<Vector3> pts, float[] arcs, float targetArc)
        {
            int n = pts.Count;
            if (n == 0) return Vector3.Zero;
            if (n == 1 || targetArc <= 0f) return pts[0];
            if (targetArc >= arcs[n - 1]) return pts[n - 1];

            int lo = 0;
            int hi = n - 1;
            while (lo + 1 < hi)
            {
                int mid = (lo + hi) >> 1;
                if (arcs[mid] <= targetArc) lo = mid;
                else hi = mid;
            }
            float span = arcs[hi] - arcs[lo];
            float frac = span > 1e-6f ? (targetArc - arcs[lo]) / span : 0f;
            return Vector3.Lerp(pts[lo], pts[hi], frac);
        }

        private static List<Vector3> SubsamplePolylineByArc(IReadOnlyList<Vector3> pts, float stepMm)
        {
            var res = new List<Vector3>(Math.Max(2, pts.Count / 8));
            if (pts.Count == 0) return res;
            res.Add(pts[0]);
            float acc = 0f;
            for (int k = 1; k < pts.Count; k++)
            {
                acc += Vector3.Distance(pts[k], pts[k - 1]);
                if (acc >= stepMm || k == pts.Count - 1)
                {
                    if ((pts[k] - res[^1]).LengthSquared() > 1e-6f)
                        res.Add(pts[k]);
                    acc = 0f;
                }
            }
            if (res.Count == 1 && pts.Count > 1)
                res.Add(pts[^1]);
            return res;
        }

        private static float ComputeTotalTurningAngleDeg(IReadOnlyList<Vector3> pts)
        {
            if (pts.Count < 3) return 0f;
            // Integrate turning angle over smooth 4.5 mm chord window (eliminates sub-mm noise, catches real S-snakes)
            const float ChordStepMm = 4.5f;
            float totalRad = 0f;
            Vector3 lastAnchor = pts[0];
            Vector3 prevDir = Vector3.Zero;
            bool hasPrev = false;
            float acc = 0f;

            for (int k = 1; k < pts.Count; k++)
            {
                acc += Vector3.Distance(pts[k], pts[k - 1]);
                if (acc >= ChordStepMm || k == pts.Count - 1)
                {
                    Vector3 chord = pts[k] - lastAnchor;
                    float lenSq = chord.LengthSquared();
                    if (lenSq > 1e-6f)
                    {
                        Vector3 dir = chord / MathF.Sqrt(lenSq);
                        if (hasPrev)
                            totalRad += MathF.Acos(Math.Clamp(Vector3.Dot(prevDir, dir), -1f, 1f));
                        prevDir = dir;
                        hasPrev = true;
                        lastAnchor = pts[k];
                        acc = 0f;
                    }
                }
            }

            return totalRad * RadToDeg;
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

                    if (IsSegmentCollisionFree(start, pt, startR, midR, endR, targets, obstacles, minZAllowed, minBoltClearanceExtra,
                            tree: network.Tree, excludeEdgeA: edge.Id))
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
            float minBoltClearanceExtra,
            VascularTree? tree = null,
            int excludeEdgeA = -1,
            int excludeEdgeB = -1)
        {
            const int Samples = 9;
            float requiredBoltDist = targets.BoltKeepOutRadiusMm + minBoltClearanceExtra;
            float ribMaxR = MathF.Max(startR, MathF.Max(midR, endR));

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

            // Segment-vs-all-tree-edges clearance check (prevents opt-in ribs from piercing any third tube)
            if (tree != null)
            {
                const float EndpointExemptDistSq = 6.5f * 6.5f;
                Vector3 segMin = Vector3.Min(start, end);
                Vector3 segMax = Vector3.Max(start, end);

                foreach (VascularTreeEdge edge in tree.Edges)
                {
                    bool isAttachedEdge = edge.Id == excludeEdgeA || edge.Id == excludeEdgeB;
                    IReadOnlyList<Vector3> pts = edge.Points;
                    IReadOnlyList<float> rads = edge.Radii;
                    float wallEdge = EvaluateLocalWallThicknessMm(edge.MurrayRadiusMm, targets);
                    float pad = ribMaxR + edge.MurrayRadiusMm + wallEdge + 1.5f;

                    for (int s = 0; s < pts.Count - 1; s++)
                    {
                        Vector3 a = pts[s];
                        Vector3 b = pts[s + 1];
                        Vector3 eMin = Vector3.Min(a, b);
                        Vector3 eMax = Vector3.Max(a, b);
                        if (!AabbOverlaps(segMin, segMax, eMin, eMax, pad))
                            continue;

                        float d = SegmentToSegmentDistance(start, end, a, b, out float tRib, out float tEdge);
                        Vector3 qRib = Vector3.Lerp(start, end, tRib);
                        if (isAttachedEdge &&
                            (Vector3.DistanceSquared(qRib, start) < EndpointExemptDistSq ||
                             Vector3.DistanceSquared(qRib, end) < EndpointExemptDistSq))
                            continue;

                        float rRib = tRib <= 0.5f
                            ? startR + (midR - startR) * (2.0f * tRib)
                            : midR + (endR - midR) * (2.0f * (tRib - 0.5f));
                        float rEdge = rads[s] + tEdge * (rads[s + 1] - rads[s]);
                        float outerEdge = rEdge + EvaluateLocalWallThicknessMm(rEdge, targets);
                        if (d < rRib + outerEdge + 0.5f)
                            return false;
                    }
                }
            }

            return true;
        }

        private static float ComputeBoltClearance(
            Vector3 center,
            Vector3 localZ,
            float rFluid,
            float wall,
            in CrossSectionSpec section,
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
                    ? section.Radius(rFluid, toBolt / dist, localZ, endCircularFade) + wall
                    : section.Radius(rFluid, Vector3.UnitX, localZ, endCircularFade) + wall;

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
            in CrossSectionSpec section,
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
                    ? section.Radius(rFluid, toObs / dist, localZ, endCircularFade) + wall
                    : section.Radius(rFluid, -Vector3.UnitZ, localZ, endCircularFade) + wall;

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
