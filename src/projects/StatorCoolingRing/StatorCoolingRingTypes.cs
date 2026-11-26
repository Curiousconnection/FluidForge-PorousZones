using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Fixed geometric, interface, and packaging constants for <c>StatorCoolingRing</c>.
    /// </summary>
    public static class StatorCoolingRingConstants
    {
        public const int OutletCount = 12;

        public const float DefaultPitchCircleRadiusMm = 65.0f;
        public const float DefaultOutletRadiusMm = 2.0f;
        public const float OutletKneeZMm = 5.0f;
        public const float PortOverhangMm = 6.0f;

        public const float DefaultInletRadiusMm = 6.5f;
        public const float DefaultInletXMm = -108.0f;
        public const float DefaultInletZMm = 20.0f;
        public const float DefaultInletSplitXMm = -90.0f;
        public static readonly Vector3 FixedFluidSeedPoint = new(-100.0f, 0.0f, DefaultInletZMm);

        public static readonly float[] BoltAnglesDeg = { 60f, 120f, 240f, 300f };
        public const float DefaultBoltCircleRadiusMm = 84.0f;
        public const float DefaultBoltHoleRadiusMm = 2.75f;
        public const float DefaultBoltSeatHeightMm = 7.0f;
        public const float DefaultBoltCounterboreRadiusMm = 5.0f;
        public const float DefaultBoltDomeOuterRadiusMm = 8.2f;
        public const float DefaultBoltDomeHeightMm = 13.5f;
        public const float DefaultBoltKeepOutRadiusMm = 6.2f;
        public const float DefaultMinRequiredBoltClearanceMm = 2.0f;
        public const float DefaultMinRequiredObstacleClearanceMm = 2.0f;

        public const float DefaultFlangeInnerRadiusMm = 53.0f;
        public const float DefaultFlangeOuterRadiusMm = 76.8f;
        public const float DefaultFlangeHeightMm = 6.0f;
        public const float DefaultInnerORingRadiusMm = 56.8f;
        public const float DefaultOuterORingRadiusMm = 72.4f;
        public const float DefaultORingWidthMm = 3.2f;
        public const float DefaultORingDepthMm = 2.0f;
        public const float DefaultDowelPinRadiusMm = 2.0f;
        public const float DefaultDowelPinDepthMm = 6.0f;

        public const float DefaultWallThicknessMm = 2.5f;
        public const float DefaultMinInnerRadiusMm = 46.0f;
        public const float DefaultMaxOuterRadiusMm = 94.0f;
        public const float DefaultMaxTotalHeightMm = 54.0f;
        public const float DefaultMinBranchRadiusMm = 1.5f;
        public const float DefaultMaxFluidVolumeMm3 = 180000.0f;
        public const float DefaultMaxPrintableSolidVolumeMm3 = 360000.0f;
        public const float DefaultExportPrintableSolid = 1.0f;
        public const float DefaultExportContextEnvironment = 1.0f;

        public const float HexBackXMm = -96.5f;
        public const float HexKeepOutPlaneXMm = -93.5f;
        public const float HexRibClearanceXMm = -94.5f;
        public const float InletCorridorCutoffXMm = -76.0f;

        public const float DegToRad = MathF.PI / 180.0f;
        public const float RadToDeg = 180.0f / MathF.PI;
    }

    /// <summary>
    /// Cylindrical capsule representing a physical stator harness or sensor keep-out obstacle.
    /// </summary>
    public readonly record struct ObstacleCapsule(
        string Name,
        Vector3 Start,
        Vector3 End,
        float RadiusMm);

    /// <summary>
    /// Build-direction-agnostic geometric keep-in signed distance interface.
    /// Positive distance means inside the admissible envelope; <paramref name="inwardGrad"/> points inward.
    /// </summary>
    public interface ISdfKeepIn
    {
        float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad);
    }

    /// <summary>
    /// Build-direction-agnostic geometric obstacle signed distance interface.
    /// Positive distance means outside the obstacle; <paramref name="outwardGrad"/> points away from the obstacle.
    /// </summary>
    public interface ISdfObstacle
    {
        float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad);
    }

    /// <summary>
    /// Build-direction-agnostic vascular boundary port descriptor.
    /// </summary>
    public readonly record struct VascularPort(
        string Name,
        Vector3 Position,
        Vector3 InwardTangent,
        float RadiusMm,
        float FlowWeight);

    /// <summary>
    /// Radial annular keep-in SDF (<c>R_in &lt;= R &lt;= R_out</c>) with inlet-corridor outer-wall exemption.
    /// </summary>
    public sealed class StatorRadialKeepInSdf : ISdfKeepIn
    {
        private readonly float _minInnerR;
        private readonly float _maxOuterR;
        private readonly float _inletZ;
        private readonly float _inletCorridorRadius;
        private readonly float _inletCutoffX;

        public StatorRadialKeepInSdf(
            float minInnerR,
            float maxOuterR,
            float inletZ = StatorCoolingRingConstants.DefaultInletZMm,
            float inletCorridorRadius = 10.0f,
            float inletCutoffX = StatorCoolingRingConstants.InletCorridorCutoffXMm)
        {
            _minInnerR = minInnerR;
            _maxOuterR = maxOuterR;
            _inletZ = inletZ;
            _inletCorridorRadius = inletCorridorRadius;
            _inletCutoffX = inletCutoffX;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float rXY = MathF.Sqrt(pos.X * pos.X + pos.Y * pos.Y);
            Vector3 radialXY = rXY > 1e-6f ? new Vector3(pos.X / rXY, pos.Y / rXY, 0f) : Vector3.UnitX;

            float dIn = rXY - _minInnerR;
            float dz = pos.Z - _inletZ;
            float rInletAxis = MathF.Sqrt(pos.Y * pos.Y + dz * dz);
            bool inInletCorridor = pos.X < _inletCutoffX && rInletAxis <= _inletCorridorRadius;
            float dOut = inInletCorridor ? 100.0f : _maxOuterR - rXY;

            if (dIn <= dOut)
            {
                inwardGrad = radialXY;
                return dIn;
            }

            inwardGrad = -radialXY;
            return dOut;
        }
    }

    /// <summary>
    /// Axial keep-in SDF (<c>Z_min &lt;= Z &lt;= Z_max</c>) with vertical outlet-funnel floor exemption.
    /// </summary>
    public sealed class StatorAxialKeepInSdf : ISdfKeepIn
    {
        private readonly float _minZ;
        private readonly float _maxZ;
        private readonly float _outletFloorZ;
        private readonly Vector2[] _outletXY;
        private readonly float _funnelRadiusSq;
        private readonly float _zLandMax;

        public StatorAxialKeepInSdf(
            float minZ,
            float maxZ,
            IReadOnlyList<Vector2> outletXY,
            float funnelRadius,
            float zLandMax,
            float outletFloorZ = StatorCoolingRingConstants.OutletKneeZMm - 0.5f)
        {
            _minZ = minZ;
            _maxZ = maxZ;
            _outletFloorZ = outletFloorZ;
            _outletXY = new Vector2[outletXY.Count];
            for (int i = 0; i < outletXY.Count; i++)
                _outletXY[i] = outletXY[i];
            _funnelRadiusSq = funnelRadius * funnelRadius;
            _zLandMax = zLandMax;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float effectiveMinZ = _minZ;
            if (pos.Z <= _zLandMax)
            {
                for (int i = 0; i < _outletXY.Length; i++)
                {
                    float dx = pos.X - _outletXY[i].X;
                    float dy = pos.Y - _outletXY[i].Y;
                    if (dx * dx + dy * dy <= _funnelRadiusSq)
                    {
                        effectiveMinZ = _outletFloorZ;
                        break;
                    }
                }
            }

            float dBottom = pos.Z - effectiveMinZ;
            float dTop = _maxZ - pos.Z;
            if (dBottom <= dTop)
            {
                inwardGrad = Vector3.UnitZ;
                return dBottom;
            }

            inwardGrad = -Vector3.UnitZ;
            return dTop;
        }
    }

    /// <summary>
    /// Composite stator ring keep-in SDF combining radial annulus and axial height bounds.
    /// </summary>
    public sealed class StatorRingKeepInSdf : ISdfKeepIn
    {
        private readonly StatorRadialKeepInSdf _radial;
        private readonly StatorAxialKeepInSdf _axial;

        public StatorRingKeepInSdf(StatorRadialKeepInSdf radial, StatorAxialKeepInSdf axial)
        {
            _radial = radial;
            _axial = axial;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 inwardGrad)
        {
            float dR = _radial.EvaluateDistanceAndGradient(pos, out Vector3 gR);
            float dZ = _axial.EvaluateDistanceAndGradient(pos, out Vector3 gZ);

            if (dR < 0f && dZ < 0f)
            {
                Vector3 combined = -dR * gR + -dZ * gZ;
                float len = combined.Length();
                inwardGrad = len > 1e-6f ? combined / len : gR;
                return -MathF.Sqrt(dR * dR + dZ * dZ);
            }

            if (dR <= dZ)
            {
                inwardGrad = gR;
                return dR;
            }

            inwardGrad = gZ;
            return dZ;
        }
    }

    /// <summary>
    /// Vertical cylindrical keep-out shaft obstacle SDF (e.g. M5 bolt access column).
    /// </summary>
    public sealed class VerticalCylinderObstacleSdf : ISdfObstacle
    {
        private readonly float _cx;
        private readonly float _cy;
        private readonly float _zMin;
        private readonly float _zMax;
        private readonly float _radius;

        public VerticalCylinderObstacleSdf(float cx, float cy, float zMin, float zMax, float radius)
        {
            _cx = cx;
            _cy = cy;
            _zMin = zMin;
            _zMax = zMax;
            _radius = radius;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            float clampedZ = Math.Clamp(pos.Z, _zMin, _zMax);
            Vector3 axisPt = new(_cx, _cy, clampedZ);
            Vector3 diff = pos - axisPt;
            float dist = diff.Length();
            if (dist > 1e-6f)
            {
                outwardGrad = diff / dist;
                return dist - _radius;
            }

            float rXY = MathF.Sqrt(pos.X * pos.X + pos.Y * pos.Y);
            outwardGrad = rXY > 1e-6f ? new Vector3(-pos.X / rXY, -pos.Y / rXY, 0f) : Vector3.UnitZ;
            return -_radius;
        }
    }

    /// <summary>
    /// Capsule obstacle SDF wrapping an <see cref="ObstacleCapsule"/>.
    /// </summary>
    public sealed class CapsuleObstacleSdf : ISdfObstacle
    {
        private readonly ObstacleCapsule _capsule;

        public CapsuleObstacleSdf(ObstacleCapsule capsule)
        {
            _capsule = capsule;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            Vector3 ab = _capsule.End - _capsule.Start;
            float abSq = ab.LengthSquared();
            float t = abSq > 1e-8f ? Math.Clamp(Vector3.Dot(pos - _capsule.Start, ab) / abSq, 0f, 1f) : 0f;
            Vector3 closest = _capsule.Start + t * ab;
            Vector3 diff = pos - closest;
            float dist = diff.Length();
            if (dist > 1e-6f)
            {
                outwardGrad = diff / dist;
                return dist - _capsule.RadiusMm;
            }

            outwardGrad = Vector3.UnitZ;
            return -_capsule.RadiusMm;
        }
    }

    /// <summary>
    /// SW-24 hex wrench clearance half-space obstacle SDF (<c>X &gt;= planeXMm</c>) with coaxial inlet corridor exemption.
    /// </summary>
    public sealed class Sw24HexPlaneObstacleSdf : ISdfObstacle
    {
        private readonly float _planeXMm;
        private readonly float _inletZMm;
        private readonly float _coaxialExemptRadius;
        private readonly float _inletCutoffX;

        public Sw24HexPlaneObstacleSdf(
            float planeXMm = StatorCoolingRingConstants.HexBackXMm,
            float inletZMm = StatorCoolingRingConstants.DefaultInletZMm,
            float coaxialExemptRadius = 4.0f,
            float inletCutoffX = StatorCoolingRingConstants.InletCorridorCutoffXMm)
        {
            _planeXMm = planeXMm;
            _inletZMm = inletZMm;
            _coaxialExemptRadius = coaxialExemptRadius;
            _inletCutoffX = inletCutoffX;
        }

        public float EvaluateDistanceAndGradient(Vector3 pos, out Vector3 outwardGrad)
        {
            outwardGrad = Vector3.UnitX;
            float dz = pos.Z - _inletZMm;
            float rInletAxis = MathF.Sqrt(pos.Y * pos.Y + dz * dz);
            if (rInletAxis <= _coaxialExemptRadius && pos.X < _inletCutoffX && pos.X >= _planeXMm - 0.5f)
                return 100.0f;

            return pos.X - _planeXMm;
        }
    }

    /// <summary>
    /// Resolved fixed mechanical interface and packaging limits for <c>StatorCoolingRing</c>.
    /// </summary>
    public sealed record StatorCoolingRingTargets(
        float PitchCircleRadiusMm,
        float OutletRadiusMm,
        float InletRadiusMm,
        float BoltCircleRadiusMm,
        float BoltHoleRadiusMm,
        float BoltKeepOutRadiusMm,
        float MinRequiredBoltClearanceMm,
        float MinRequiredObstacleClearanceMm,
        float WallThicknessMm,
        float MinInnerRadiusMm,
        float MaxOuterRadiusMm,
        float MaxTotalHeightMm,
        float MinBranchRadiusMm,
        float MaxFluidVolumeMm3,
        float MaxPrintableSolidVolumeMm3,
        bool ExportPrintableSolid,
        bool ExportContextEnvironment,
        bool EnableFarSideBridge = false)
    {
        public static StatorCoolingRingTargets FromProject(ProjectConfig? project)
        {
            IReadOnlyDictionary<string, float>? t = project?.OptimizationTargets;
            float minBoltClearance = ReadTarget(t, "MinRequiredBoltClearanceMm",
                ReadTarget(t, "MinBoltClearanceMm", StatorCoolingRingConstants.DefaultMinRequiredBoltClearanceMm));
            float minObstacleClearance = ReadTarget(t, "MinRequiredObstacleClearanceMm",
                ReadTarget(t, "MinObstacleClearanceMm", StatorCoolingRingConstants.DefaultMinRequiredObstacleClearanceMm));

            return new StatorCoolingRingTargets(
                PitchCircleRadiusMm: ReadPositiveTarget(t, "PitchCircleRadiusMm", StatorCoolingRingConstants.DefaultPitchCircleRadiusMm),
                OutletRadiusMm: ReadPositiveTarget(t, "OutletRadiusMm", StatorCoolingRingConstants.DefaultOutletRadiusMm),
                InletRadiusMm: ReadPositiveTarget(t, "InletRadiusMm", StatorCoolingRingConstants.DefaultInletRadiusMm),
                BoltCircleRadiusMm: ReadPositiveTarget(t, "BoltCircleRadiusMm", StatorCoolingRingConstants.DefaultBoltCircleRadiusMm),
                BoltHoleRadiusMm: ReadPositiveTarget(t, "BoltHoleRadiusMm", StatorCoolingRingConstants.DefaultBoltHoleRadiusMm),
                BoltKeepOutRadiusMm: ReadPositiveTarget(t, "BoltKeepOutRadiusMm", StatorCoolingRingConstants.DefaultBoltKeepOutRadiusMm),
                MinRequiredBoltClearanceMm: minBoltClearance,
                MinRequiredObstacleClearanceMm: minObstacleClearance,
                WallThicknessMm: ReadPositiveTarget(t, "WallThicknessMm", StatorCoolingRingConstants.DefaultWallThicknessMm),
                MinInnerRadiusMm: ReadPositiveTarget(t, "MinInnerRadiusMm", StatorCoolingRingConstants.DefaultMinInnerRadiusMm),
                MaxOuterRadiusMm: ReadPositiveTarget(t, "MaxOuterRadiusMm", StatorCoolingRingConstants.DefaultMaxOuterRadiusMm),
                MaxTotalHeightMm: ReadPositiveTarget(t, "MaxTotalHeightMm", StatorCoolingRingConstants.DefaultMaxTotalHeightMm),
                MinBranchRadiusMm: ReadPositiveTarget(t, "MinBranchRadiusMm", StatorCoolingRingConstants.DefaultMinBranchRadiusMm),
                MaxFluidVolumeMm3: ReadPositiveTarget(t, "MaxFluidVolumeMm3", StatorCoolingRingConstants.DefaultMaxFluidVolumeMm3),
                MaxPrintableSolidVolumeMm3: ReadPositiveTarget(t, "MaxPrintableSolidVolumeMm3", StatorCoolingRingConstants.DefaultMaxPrintableSolidVolumeMm3),
                ExportPrintableSolid: ReadTarget(t, "ExportPrintableSolid", StatorCoolingRingConstants.DefaultExportPrintableSolid) > 0.5f,
                ExportContextEnvironment: ReadTarget(t, "ExportContextEnvironment", StatorCoolingRingConstants.DefaultExportContextEnvironment) > 0.5f,
                EnableFarSideBridge: ReadTarget(t, "EnableFarSideBridge", 0.0f) > 0.5f);
        }

        public ProjectConfig ToProjectConfig() => new()
        {
            OptimizationTargets = new Dictionary<string, float>
            {
                ["PitchCircleRadiusMm"] = PitchCircleRadiusMm,
                ["OutletRadiusMm"] = OutletRadiusMm,
                ["InletRadiusMm"] = InletRadiusMm,
                ["BoltCircleRadiusMm"] = BoltCircleRadiusMm,
                ["BoltHoleRadiusMm"] = BoltHoleRadiusMm,
                ["BoltKeepOutRadiusMm"] = BoltKeepOutRadiusMm,
                ["MinRequiredBoltClearanceMm"] = MinRequiredBoltClearanceMm,
                ["MinRequiredObstacleClearanceMm"] = MinRequiredObstacleClearanceMm,
                ["WallThicknessMm"] = WallThicknessMm,
                ["MinInnerRadiusMm"] = MinInnerRadiusMm,
                ["MaxOuterRadiusMm"] = MaxOuterRadiusMm,
                ["MaxTotalHeightMm"] = MaxTotalHeightMm,
                ["MinBranchRadiusMm"] = MinBranchRadiusMm,
                ["MaxFluidVolumeMm3"] = MaxFluidVolumeMm3,
                ["MaxPrintableSolidVolumeMm3"] = MaxPrintableSolidVolumeMm3,
                ["ExportPrintableSolid"] = ExportPrintableSolid ? 1.0f : 0.0f,
                ["ExportContextEnvironment"] = ExportContextEnvironment ? 1.0f : 0.0f
            }
        };

        private static float ReadTarget(IReadOnlyDictionary<string, float>? targets, string key, float fallback)
        {
            if (targets != null && targets.TryGetValue(key, out float value) && float.IsFinite(value))
                return value;
            return fallback;
        }

        private static float ReadPositiveTarget(IReadOnlyDictionary<string, float>? targets, string key, float fallback)
        {
            if (targets == null || !targets.TryGetValue(key, out float value))
                return fallback;
            if (!float.IsFinite(value) || value <= 0f)
            {
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} StatorCoolingRing OptimizationTargets.{key} must be finite and > 0 (got {value}).");
            }
            return value;
        }
    }

    /// <summary>
    /// Validated 13 continuous design parameters for the v4 geodesic BOT/GCO vascular <c>StatorCoolingRing</c> generator.
    /// </summary>
    public readonly record struct StatorCoolingRingParams(
        float BranchingAlpha,
        float TargetBranchAngleDeg,
        float MinBendRadiusRatio,
        float PathBalanceWeight,
        float MurrayExponent,
        float BaseChannelScale,
        float UpperLowerSplitBias,
        float ElevationBaseMm,
        float ElevationTiltMm,
        float ObstacleOverpassBias,
        float CrossSectionAspect,
        float HydraulicBalanceGain,
        float ResidualThroatTilt)
    {
        public static readonly string[] ParameterNames =
        {
            "BranchingAlpha",
            "TargetBranchAngleDeg",
            "MinBendRadiusRatio",
            "PathBalanceWeight",
            "MurrayExponent",
            "BaseChannelScale",
            "UpperLowerSplitBias",
            "ElevationBaseMm",
            "ElevationTiltMm",
            "ObstacleOverpassBias",
            "CrossSectionAspect",
            "HydraulicBalanceGain",
            "ResidualThroatTilt"
        };

        public static StatorCoolingRingParams Read(IReadOnlyDictionary<string, float> parameters)
        {
            ArgumentNullException.ThrowIfNull(parameters);
            return new StatorCoolingRingParams(
                BranchingAlpha: ReadParam(parameters, "BranchingAlpha"),
                TargetBranchAngleDeg: ReadParam(parameters, "TargetBranchAngleDeg"),
                MinBendRadiusRatio: ReadParam(parameters, "MinBendRadiusRatio"),
                PathBalanceWeight: ReadParam(parameters, "PathBalanceWeight"),
                MurrayExponent: ReadParam(parameters, "MurrayExponent"),
                BaseChannelScale: ReadParam(parameters, "BaseChannelScale"),
                UpperLowerSplitBias: ReadParam(parameters, "UpperLowerSplitBias"),
                ElevationBaseMm: ReadParam(parameters, "ElevationBaseMm"),
                ElevationTiltMm: ReadParam(parameters, "ElevationTiltMm"),
                ObstacleOverpassBias: ReadParam(parameters, "ObstacleOverpassBias"),
                CrossSectionAspect: ReadParam(parameters, "CrossSectionAspect"),
                HydraulicBalanceGain: ReadParam(parameters, "HydraulicBalanceGain"),
                ResidualThroatTilt: ReadParam(parameters, "ResidualThroatTilt"));
        }

        public static bool HasAllParameters(ModelRecord record, ProjectConfig project)
        {
            foreach (string name in ParameterNames)
            {
                bool inActive = record.ActiveParameters != null && record.ActiveParameters.ContainsKey(name);
                bool inBase = project.BaseParameters != null && project.BaseParameters.ContainsKey(name);
                if (!inActive && !inBase)
                    return false;
            }
            return true;
        }

        private static float ReadParam(IReadOnlyDictionary<string, float> parameters, string name)
        {
            if (parameters.TryGetValue(name, out float value) && float.IsFinite(value))
                return value;

            throw new InvalidOperationException(
                $"[GEOMETRY] Missing or non-finite parameter '{name}' for StatorCoolingRing. Present: "
                + (parameters.Count > 0 ? string.Join(", ", parameters.Keys) : "(none)")
                + ". Add it to BaseParameters and ParameterBounds in project.json.");
        }
    }

    /// <summary>
    /// Node classification in the explicit <see cref="VascularTree"/> graph.
    /// </summary>
    public enum VascularTreeNodeKind
    {
        InletRoot,
        Bifurcation,
        OutletTerminal
    }

    /// <summary>
    /// Vertex in the explicit vascular tree graph.
    /// </summary>
    public sealed record VascularTreeNode(
        int Id,
        VascularTreeNodeKind Kind,
        Vector3 Position,
        Vector3 Tangent,
        int ParentEdgeId,
        IReadOnlyList<int> ChildEdgeIds,
        int OutletIndex = -1);

    /// <summary>
    /// Directed polyline edge in the explicit vascular tree graph, swept once in PicoGK.
    /// </summary>
    public sealed record VascularTreeEdge(
        int Id,
        int ParentNodeId,
        int ChildNodeId,
        float FlowWeight,
        float MurrayRadiusMm,
        IReadOnlyList<Vector3> Points,
        IReadOnlyList<float> Radii,
        IReadOnlyList<float> EndCircularFades,
        bool IsBridgeEdge = false);

    /// <summary>
    /// Explicit vascular tree graph connecting the shared inlet root to all 12 outlet terminals.
    /// </summary>
    public sealed record VascularTree(
        IReadOnlyList<VascularTreeNode> Nodes,
        IReadOnlyList<VascularTreeEdge> Edges);

    /// <summary>
    /// Derived vascular flow path connecting the shared inlet split to one of the 12 stator outlets.
    /// </summary>
    public readonly record struct VascularPath(
        int OutletIndex,
        float OutletAngleDeg,
        bool IsUpperSide,
        IReadOnlyList<Vector3> Points,
        IReadOnlyList<float> FluidRadii,
        IReadOnlyList<float> LocalMultiplicity,
        float PathLengthMm,
        float ResistanceIndex,
        float BalanceFactor);

    /// <summary>
    /// Collision-checked structural rib segment with hourglass radius profile.
    /// </summary>
    public readonly record struct RibSegment(
        Vector3 Start,
        Vector3 End,
        float StartRadiusMm,
        float MidRadiusMm,
        float EndRadiusMm);

    /// <summary>
    /// Complete 12-path vascular tree and derived diagnostics produced by <see cref="StatorCoolingRingVascularEngine"/>.
    /// </summary>
    public sealed record VascularNetwork(
        VascularTree Tree,
        IReadOnlyList<VascularPath> Paths,
        int UpperCount,
        int LowerCount,
        float SplitAngleDeg,
        int UpperBoundaryPathIndex,
        int LowerBoundaryPathIndex,
        float MeanPairwiseCenterlineSpreadMm);

    /// <summary>
    /// Analytical packaging, bolt keep-out, HV-harness obstacle clearance, anti-sliver, and geometric invariant summary.
    /// </summary>
    public readonly record struct StatorCoolingRingPackagingReport(
        float InnerRadiusMm,
        float OuterRadiusMm,
        float TotalHeightMm,
        float MinBoltClearanceMm,
        float MinObstacleClearanceMm,
        float MinBranchRadiusMm,
        float MinUnbundledGapMm,
        int SliverGapCount,
        bool IsFeasible,
        int SelfIntersectionCount,
        int UnintendedCrossOrMergeCount,
        float MinBendRadiusRatio,
        float MinBifurcationAngleDeg,
        float MaxBifurcationAngleDeg);
}
