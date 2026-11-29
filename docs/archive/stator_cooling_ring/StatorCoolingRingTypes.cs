using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using KV = FluidForge.Kernels.Vascular;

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
    /// Cross-section profile mode for vascular channel sweeps.
    /// </summary>
    public enum CrossSectionProfile
    {
        /// <summary>0: C1-smooth 45-degree self-supporting teardrop (metal LPBF, large diameters).</summary>
        SmoothTeardrop45 = 0,
        /// <summary>1: exact circle (default; FDM/PLA, SLS/MJF, SLA). <c>CrossSectionAspect</c> is inactive.</summary>
        Circular = 1,
        /// <summary>2: roof-less ellipse driven by <c>CrossSectionAspect</c>.</summary>
        Elliptical = 2
    }

    /// <summary>
    /// The single cross-section description handed through engine, packaging report, sweeper, solid and hydraulics
    /// (plan B8). <see cref="Aspect"/> is forced to 1 for <see cref="CrossSectionProfile.Circular"/>.
    /// </summary>
    public readonly record struct CrossSectionSpec(CrossSectionProfile Profile, Vector3 BuildDirection, float Aspect)
    {
        public static CrossSectionSpec Create(CrossSectionProfile profile, Vector3 buildDirection, float aspect)
        {
            Vector3 dir = buildDirection.LengthSquared() > 1e-8f ? Vector3.Normalize(buildDirection) : Vector3.UnitZ;
            float a = profile == CrossSectionProfile.Circular || !float.IsFinite(aspect) ? 1.0f : MathF.Max(0.25f, aspect);
            return new CrossSectionSpec(profile, dir, a);
        }

        /// <summary>True when the aspect parameter has an effect on the geometry.</summary>
        public bool AspectIsActive => Profile != CrossSectionProfile.Circular;

        /// <summary>Fluid cross-section radius in world direction <paramref name="dirWorld"/> for centerline tangent <paramref name="tangent"/>.</summary>
        public float Radius(float fluidRadiusMm, Vector3 dirWorld, Vector3 tangent, float endCircularFade = 1.0f)
            => StatorCoolingRingVascularEngine.EvaluateTeardropCrossSectionRadius(
                fluidRadiusMm, Aspect, dirWorld, tangent, endCircularFade, Profile, BuildDirection);

        /// <summary>Largest radius over all directions (conservative envelope, used for spacing).</summary>
        public float MaxRadiusFactor => Profile switch
        {
            CrossSectionProfile.Circular => 1.0f,
            CrossSectionProfile.Elliptical => MathF.Sqrt(MathF.Max(Aspect, 1.0f / Aspect)),
            _ => 1.42f * MathF.Sqrt(MathF.Max(Aspect, 1.0f / Aspect))
        };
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
        bool EnableFarSideBridge = false,
        bool EnableInterTubeRibs = false,
        bool AdditivePreBalancing = true,
        CrossSectionProfile CrossSectionProfile = CrossSectionProfile.Circular,
        Vector3? BuildDirection = null)
    {
        /// <summary>Normalized additive-manufacturing build direction (default <c>+Z</c>).</summary>
        public Vector3 BuildDirectionUnit =>
            BuildDirection is { } b && b.LengthSquared() > 1e-8f ? Vector3.Normalize(b) : Vector3.UnitZ;

        /// <summary>Resolves the active cross-section description for design <paramref name="p"/>.</summary>
        public CrossSectionSpec Section(in StatorCoolingRingParams p)
            => CrossSectionSpec.Create(CrossSectionProfile, BuildDirectionUnit, p.CrossSectionAspect);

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
                EnableFarSideBridge: ReadTarget(t, "EnableFarSideBridge", 0.0f) > 0.5f,
                EnableInterTubeRibs: ReadTarget(t, "EnableInterTubeRibs", 0.0f) > 0.5f,
                AdditivePreBalancing: ReadTarget(t, "AdditivePreBalancing", 1.0f) > 0.5f,
                CrossSectionProfile: ReadProfile(t),
                BuildDirection: new Vector3(
                    ReadTarget(t, "BuildDirectionX", 0.0f),
                    ReadTarget(t, "BuildDirectionY", 0.0f),
                    ReadTarget(t, "BuildDirectionZ", 1.0f)));
        }

        private static CrossSectionProfile ReadProfile(IReadOnlyDictionary<string, float>? t)
        {
            float v = ReadTarget(t, "CrossSectionProfile", (float)CrossSectionProfile.Circular);
            int code = (int)MathF.Round(v);
            if (code < 0 || code > 2 || MathF.Abs(v - code) > 1e-3f)
            {
                throw new InvalidOperationException(
                    $"{OutputConventions.ConfigTag} StatorCoolingRing OptimizationTargets.CrossSectionProfile must be 0 (teardrop), 1 (circular) or 2 (elliptical) (got {v}).");
            }
            return (CrossSectionProfile)code;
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
                ["ExportContextEnvironment"] = ExportContextEnvironment ? 1.0f : 0.0f,
                ["EnableInterTubeRibs"] = EnableInterTubeRibs ? 1.0f : 0.0f,
                ["AdditivePreBalancing"] = AdditivePreBalancing ? 1.0f : 0.0f,
                ["CrossSectionProfile"] = (float)CrossSectionProfile,
                ["BuildDirectionX"] = BuildDirectionUnit.X,
                ["BuildDirectionY"] = BuildDirectionUnit.Y,
                ["BuildDirectionZ"] = BuildDirectionUnit.Z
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
    /// Validated 11 continuous design parameters for the v4.1 geodesic BOT/GCO vascular <c>StatorCoolingRing</c> generator.
    /// </summary>
    public readonly record struct StatorCoolingRingParams(
        float BranchingAlpha,
        float TargetBranchAngleDeg,
        float MinBendRadiusRatio,
        float PathBalanceWeight,
        float MurrayExponent,
        float BaseChannelScale,
        float UpperLowerSplitBias,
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
                ObstacleOverpassBias: ReadParam(parameters, "ObstacleOverpassBias"),
                CrossSectionAspect: ReadOptionalParam(parameters, "CrossSectionAspect", 1.0f),
                HydraulicBalanceGain: ReadParam(parameters, "HydraulicBalanceGain"),
                ResidualThroatTilt: ReadParam(parameters, "ResidualThroatTilt"));
        }

        /// <summary>Parameters that may be absent (inactive axis for the circular default profile).</summary>
        public static readonly string[] OptionalParameterNames = { "CrossSectionAspect" };

        public static bool HasAllParameters(ModelRecord record, ProjectConfig project)
        {
            foreach (string name in ParameterNames)
            {
                if (Array.IndexOf(OptionalParameterNames, name) >= 0)
                    continue;
                bool inActive = record.ActiveParameters != null && record.ActiveParameters.ContainsKey(name);
                bool inBase = project.BaseParameters != null && project.BaseParameters.ContainsKey(name);
                if (!inActive && !inBase)
                    return false;
            }
            return true;
        }

        private static float ReadOptionalParam(IReadOnlyDictionary<string, float> parameters, string name, float fallback)
            => parameters.TryGetValue(name, out float value) && float.IsFinite(value) ? value : fallback;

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
        float MeanPairwiseCenterlineSpreadMm,
        KV.VascularTopologyGraph? KernelGraph = null,
        KV.VascularProblemSpec? KernelProblem = null,
        KV.VascularQualityReport? KernelQuality = null,
        float PredictedPressureDropPa = 0f,
        float PredictedFlowImbalanceCv = 0f,
        KV.VascularChannelReynolds ChannelReynolds = default);

    /// <summary>
    /// Single source of truth for every vascular flow-quality gate limit (v4.2, principle 2 "one checker, one truth").
    /// The hard gates are evaluated by <see cref="VascularGateEvaluator"/> for the analytical report, the pre-CFD
    /// constraint evaluator, and every test. The <c>Target*</c> corridors are the stricter internal aims the engine
    /// constructs towards, so a design never lands exactly on a hard limit.
    /// </summary>
    /// <remarks>
    /// Measurement definitions (binding, see <c>.plans/phase4_3a_vascular_v4_2_robustheit_und_abschluss.md</c> B2/O10):
    /// bifurcation opening and parent-to-child turn are measured on the true local tangent at arc length
    /// <c>Δs = min(0.45·L, max(2·r_parent, 6 mm))</c> (terminal edges: before the landing arc);
    /// bend ratio is <c>R_c / D</c> on a diameter-scaled arc window <c>w = clamp(0.4·D, 1.5, 3.0) mm</c>;
    /// excess turn is measured per edge (depth-invariant) against the string-pulled corridor.
    /// </remarks>
    public sealed record VascularQualityLimits
    {
        /// <summary>Shared default instance used by engine, gate, and tests.</summary>
        public static VascularQualityLimits Default { get; } = new();

        // ---- Hard gates (never softened) ----
        public float MinBendRadiusRatio { get; init; } = 1.25f;
        public float MaxJunctionTurnDeg { get; init; } = 60.0f;
        public float MinBifurcationDeg { get; init; } = 22.0f;
        public float MaxBifurcationDeg { get; init; } = 75.0f;
        public float MaxTaperSlope { get; init; } = 0.35f;
        public float MaxNormalizedTortuosity { get; init; } = 1.0f;
        public float MaxExcessTurnPerEdgeDeg { get; init; } = 150.0f;
        public float MinUnbundledGapMm { get; init; } = 1.5f;
        public int MaxSelfIntersections { get; init; } = 0;
        public int MaxUnintendedCrossOrMerges { get; init; } = 0;
        public int MaxSliverGaps { get; init; } = 0;

        // ---- Engine target corridors (one safety step inside each hard gate) ----
        public float TargetBendRadiusRatio { get; init; } = 1.42f;
        public float TargetMaxBifurcationDeg { get; init; } = 70.0f;
        public float TargetMinBifurcationDeg { get; init; } = 26.0f;
        public float TargetMaxJunctionTurnDeg { get; init; } = 52.0f;
        public float TargetMaxTaperSlope { get; init; } = 0.31f;
        public float TargetMinUnbundledGapMm { get; init; } = 1.8f;
    }

    /// <summary>
    /// One evaluated hard gate: <c>NormalizedMargin &gt;= 0</c> means satisfied.
    /// Margins are scaled by the limit magnitude (or 1 for zero-limit count gates) so gates are comparable.
    /// </summary>
    public readonly record struct VascularGateResult(
        string Name,
        float Value,
        float Limit,
        bool IsLowerBound,
        float NormalizedMargin)
    {
        public bool Passed => float.IsFinite(Value) && NormalizedMargin >= 0f;
    }

    /// <summary>
    /// Evaluates the 9 hard pre-CFD geometry gates of <c>StatorCoolingRing</c> (v5 kernel Single Source of Truth).
    /// Soft flow heuristics (<c>MaxBifurcationAngleDeg</c>, <c>NormalizedTortuosity</c>, <c>MaxExcessTurnAngleDeg</c>)
    /// are diagnostics only, never hard gates (G5).
    /// </summary>
    public static class VascularGateEvaluator
    {
        /// <summary>Ordered 9 hard gate names matching <see cref="KV.VascularQualityEvaluator.HardGateNames"/>.</summary>
        public static readonly string[] GateNames =
        {
            "KeepInClearance", "ObstacleClearance", "SelfIntersection", "UnintendedCrossOrMerge",
            "SliverGap", "MinBranchRadius", "MaxTaperSlope", "MinBendRadiusRatio",
            "FluidVolumeBounds"
        };

        /// <summary>Returns (lower-bound?, limit) for every hard gate in <see cref="GateNames"/> order.</summary>
        public static (bool IsLowerBound, float Limit)[] GetLimits(StatorCoolingRingTargets targets, VascularQualityLimits? limits = null)
        {
            ArgumentNullException.ThrowIfNull(targets);
            KV.VascularHardLimits hl = KV.VascularHardLimits.Default;
            return new[]
            {
                (true, hl.MinKeepInClearanceMm),
                (true, 0.0f),
                (false, 0.0f),
                (false, 0.0f),
                (true, hl.MinUnbundledGapMm),
                (true, targets.MinBranchRadiusMm),
                (false, hl.MaxTaperSlope),
                (true, hl.MinBendRadiusRatio),
                (false, targets.MaxFluidVolumeMm3)
            };
        }

        /// <summary>Extracts the 9 hard gate values from a packaging report in <see cref="GateNames"/> order.</summary>
        public static float[] GetValues(in StatorCoolingRingPackagingReport r)
        {
            if (r.KernelQuality != null && r.KernelQuality.Gates.Count == GateNames.Length)
            {
                var vals = new float[GateNames.Length];
                for (int i = 0; i < GateNames.Length; i++)
                    vals[i] = r.KernelQuality.Gates[i].Value;
                return vals;
            }
            return new[]
            {
                r.MinKeepInClearanceMm,
                MathF.Min(r.MinBoltClearanceMm, r.MinObstacleClearanceMm),
                (float)r.SelfIntersectionCount,
                (float)r.UnintendedCrossOrMergeCount,
                r.MinUnbundledGapMm,
                r.MinBranchRadiusMm,
                r.MaxTaperSlope,
                r.MinBendRadiusRatio,
                r.EstimatedFluidVolumeMm3
            };
        }

        /// <summary>Evaluates all 9 hard gates for raw values given in <see cref="GateNames"/> order.</summary>
        public static VascularGateResult[] Evaluate(
            IReadOnlyList<float> values,
            StatorCoolingRingTargets targets,
            VascularQualityLimits? limits = null)
        {
            ArgumentNullException.ThrowIfNull(values);
            var defs = GetLimits(targets, limits);
            if (values.Count != defs.Length)
                throw new ArgumentException($"Expected {defs.Length} gate values, got {values.Count}.", nameof(values));

            var results = new VascularGateResult[defs.Length];
            for (int i = 0; i < defs.Length; i++)
            {
                var (lower, limit) = defs[i];
                float v = values[i];
                float scale = MathF.Abs(limit) > 1e-6f ? MathF.Abs(limit) : 1.0f;
                float margin = float.IsFinite(v)
                    ? (lower ? (v - limit) : (limit - v)) / scale
                    : float.NegativeInfinity;
                results[i] = new VascularGateResult(GateNames[i], v, limit, lower, margin);
            }
            return results;
        }

        /// <summary>Evaluates all 9 hard gates of a packaging report directly via the v5 kernel report when available.</summary>
        public static VascularGateResult[] Evaluate(
            in StatorCoolingRingPackagingReport report,
            StatorCoolingRingTargets targets,
            VascularQualityLimits? limits = null)
        {
            if (report.KernelQuality != null && report.KernelQuality.Gates.Count == GateNames.Length)
            {
                var defs = GetLimits(targets, limits);
                var results = new VascularGateResult[GateNames.Length];
                for (int i = 0; i < GateNames.Length; i++)
                {
                    KV.VascularGateResult kg = report.KernelQuality.Gates[i];
                    float margin = kg.Passed ? MathF.Max(0f, kg.NormalizedMargin) : MathF.Min(-1e-4f, kg.NormalizedMargin);
                    results[i] = new VascularGateResult(kg.Name, kg.Value, kg.Limit, defs[i].IsLowerBound, margin);
                }
                return results;
            }
            return Evaluate(GetValues(report), targets, limits);
        }

        /// <summary>True iff every gate passes.</summary>
        public static bool AllPassed(IReadOnlyList<VascularGateResult> results)
        {
            foreach (VascularGateResult g in results)
            {
                if (!g.Passed)
                    return false;
            }
            return true;
        }

        /// <summary>The gate with the smallest normalized margin (worst), or null when the list is empty.</summary>
        public static VascularGateResult? Worst(IReadOnlyList<VascularGateResult> results)
        {
            VascularGateResult? worst = null;
            foreach (VascularGateResult g in results)
            {
                if (worst == null || g.NormalizedMargin < worst.Value.NormalizedMargin)
                    worst = g;
            }
            return worst;
        }
    }

    /// <summary>
    /// Stable failure reason codes for the 9 hard v5 gates.
    /// </summary>
    public static class VascularReasonCodes
    {
        public const string Ok = "Ok";

        /// <summary>Maps a hard-gate name to its reason code.</summary>
        public static string FromGate(string gateName) => gateName switch
        {
            "KeepInClearance" => "KeepInClearance",
            "ObstacleClearance" => "ObstacleClearance",
            "SelfIntersection" => "SelfIntersection",
            "UnintendedCrossOrMerge" => "CrossOrMerge",
            "SliverGap" => "SliverGap",
            "MinBranchRadius" => "BranchRadius",
            "MaxTaperSlope" => "TaperSlope",
            "MinBendRadiusRatio" => "BendRadius",
            "FluidVolumeBounds" => "FluidVolume",
            _ => "Unknown"
        };

        /// <summary>Numeric code for CSV/PassiveParameters (0 = Ok, 1..10 = gate index + 1).</summary>
        public static float ToNumeric(string gateName)
        {
            int idx = Array.IndexOf(VascularGateEvaluator.GateNames, gateName);
            return idx < 0 ? 0f : idx + 1;
        }
    }

    /// <summary>
    /// Result of the validated build (plan B7): the delivered network, its report (measured on exactly the swept
    /// curves), the repair-ladder stage that produced it (0 = raw) and the reason code of the worst remaining gate.
    /// </summary>
    public sealed record VascularBuildResult(
        VascularNetwork Network,
        StatorCoolingRingPackagingReport Report,
        int RepairStage,
        string ReasonCode,
        string WorstGate,
        float WorstNormalizedMargin,
        float HomotopyT = 1.0f,
        IReadOnlyDictionary<string, float>? EffectiveParameters = null,
        string RawReasonCode = VascularReasonCodes.Ok);

    /// <summary>
    /// Location of the worst violation per geometric gate class (atlas / repair-ladder diagnostics). <c>-1</c> = none.
    /// </summary>
    public readonly record struct VascularDefectLocations(
        int WorstBendEdgeId = -1,
        float WorstBendArcMm = -1f,
        int WorstBendJunctionNodeId = -1,
        int WorstMaxBifurcationNodeId = -1,
        int WorstMinBifurcationNodeId = -1,
        int WorstJunctionTurnNodeId = -1,
        int WorstExcessTurnEdgeId = -1,
        int WorstGapEdgeA = -1,
        int WorstGapEdgeB = -1,
        int WorstObstacleEdgeId = -1,
        int WorstTaperEdgeId = -1);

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
        float MaxBifurcationAngleDeg,
        float MaxJunctionTurnAngleDeg = 0f,
        float MaxTaperSlope = 0f,
        float MaxNormalizedTortuosity = 0f,
        float MaxExcessTurnAngleDeg = 0f,
        VascularDefectLocations Locations = default,
        float MinKeepInClearanceMm = 0f,
        float EstimatedFluidVolumeMm3 = 0f,
        float PredictedPressureDropPa = 0f,
        float PredictedFlowImbalanceCv = 0f,
        KV.VascularQualityReport? KernelQuality = null);
}
