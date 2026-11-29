using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.TwoTierRing
{
    /// <summary>
    /// Fixed layout of <c>TwoTierRing</c> in millimetres (build direction +Z, flange underside on Z = 0, inlet towards -X).
    /// </summary>
    public sealed record TwoTierRingLayout
    {
        public static TwoTierRingLayout Default { get; } = new();

        // build space of the channels (walls included)
        public float InnerRadius { get; init; } = 34f;
        public float OuterRadius { get; init; } = 72f;
        public float MinZ { get; init; } = 6f;
        public float MaxZ { get; init; } = 58f;

        // inlet: straight bore in its own widening pocket outside the ring, so the first fork has room
        public float InletX { get; init; } = -84f;
        public float InletZ { get; init; } = 19f;
        public float InletRadius { get; init; } = 6.5f;
        public float PocketHalfWidth { get; init; } = 13f;
        public float PocketMouthHalfWidth { get; init; } = 26f;
        public float PocketMinZ { get; init; } = 5f;
        public float PocketMaxZ { get; init; } = 34f;

        // lower tier: vertical through the flange
        public float LowerRadius { get; init; } = 52f;
        public IReadOnlyList<float> LowerAnglesDeg { get; init; } = new[] { 0f, 33f, 66f, 99f, 132f, 180f, -33f, -66f, -99f, -132f };

        // upper tier: horizontally through the mantle, none above the inlet; a tilt > 0 turns the outlets alternately up and down
        public float UpperZUp { get; init; } = 40f;
        public float UpperZDown { get; init; } = 40f;
        public float UpperTiltDeg { get; init; } = 0f;
        public IReadOnlyList<float> UpperAnglesDeg { get; init; } =
            new[] { -148.5f, -115.5f, -82.5f, -49.5f, -16.5f, 16.5f, 49.5f, 82.5f, 115.5f, 148.5f };

        public float OutletRadius { get; init; } = 1.5f;
        public float OutletBoreLength { get; init; } = 5f;

        // obstacles: four bolts with tool access and three conduits that cross the ring
        public float BoltCircleRadius { get; init; } = 65f;
        public float BoltKeepOutRadius { get; init; } = 5.5f;
        public IReadOnlyList<float> BoltAnglesDeg { get; init; } = new[] { 66f, 132f, -66f, -132f };
        public float ConduitRadius { get; init; } = 4.5f;
        public float ObstacleClearance { get; init; } = 1.5f;

        // radial rib of the housing cover (2 mm sheet) that enters a slot of the part from above; the flange stays closed for the seals
        public float RibAngleDeg { get; init; } = 57.75f;
        public float RibThickness { get; init; } = 2f;
        public float RibMinZ { get; init; } = 7f;
        public float RibClearance { get; init; } = 0.5f;
        public bool HasRib { get; init; } = true;

        public IReadOnlyList<(Vector3 Start, Vector3 End)> Conduits => new[]
        {
            (Cylindrical(30f, 0f, 30f), Cylindrical(90f, 0f, 30f)),
            (Cylindrical(30f, 99f, 28f), Cylindrical(90f, 99f, 28f)),
            (Cylindrical(30f, -99f, 22f), Cylindrical(90f, -99f, 36f))
        };

        public static Vector3 Radial(float deg)
        {
            float rad = deg * MathF.PI / 180f;
            return new Vector3(MathF.Cos(rad), MathF.Sin(rad), 0f);
        }

        public static Vector3 Cylindrical(float r, float deg, float z) => Radial(deg) * r + new Vector3(0f, 0f, z);

        /// <summary>True when a tilted upper outlet <paramref name="index"/> points upwards (even index), false when it points downwards.</summary>
        public static bool UpperPointsUp(int index) => index % 2 == 0;
    }

    /// <summary>
    /// Problem adapter of <c>TwoTierRing</c>: one inlet, 20 outlets in two staggered tiers (10 down through the flange, 10
    /// horizontally around the mantle), four bolts,
    /// three crossing conduits and a radial rib of the housing cover that interrupts the ring. Constructed show case, not a
    /// real component. The routing kernel is not edited.
    /// </summary>
    public static class TwoTierRingProblem
    {
        /// <summary>Optimizable DNA parameters read from <c>project.json</c> (all continuous, all optional).</summary>
        public static readonly string[] DnaParameterNames =
        {
            "BranchingAlpha", "TargetBranchAngleDeg", "MinBendRadiusRatio", "PathBalanceWeight", "MurrayExponent",
            "BaseChannelScale", "ObstacleOverpassBias", "HydraulicBalanceGain", "ResidualThroatTilt"
        };

        /// <summary>Water at 40 °C, 50 L/min; must match <c>solvers/openfoam.json</c> (checked by a unit test).</summary>
        public static VascularFluidProperties Fluid { get; } = new(992.2f, 0.000653f, 8.3333e-4f);

        /// <summary>Builds the routing problem. <c>OptimizationTargets</c>: <c>CrossSectionProfile</c>, <c>CrossSectionAspect</c>,
        /// <c>WallThicknessMm</c> (minimum wall), <c>CoverRib</c>.</summary>
        public static VascularProblemSpec BuildSpec(ProjectConfig? project) => BuildSpec(project, LayoutFor(project));

        /// <summary>
        /// Layout of the project: <c>OptimizationTargets.CoverRib</c> = 0 drops the cover rib (default 1),
        /// <c>OutletDiameterMm</c> sets the bore of all outlets (default 3: outlet area / inlet area = 1.07, see the plan).
        /// </summary>
        public static TwoTierRingLayout LayoutFor(ProjectConfig? project)
        {
            IReadOnlyDictionary<string, float> t = project?.OptimizationTargets ?? new Dictionary<string, float>();
            TwoTierRingLayout layout = TwoTierRingLayout.Default;
            if (t.TryGetValue("CoverRib", out float rib) && rib < 0.5f) layout = layout with { HasRib = false };
            if (t.TryGetValue("OutletDiameterMm", out float d) && d > 0f) layout = layout with { OutletRadius = 0.5f * d };
            return layout;
        }

        internal static VascularProblemSpec BuildSpec(ProjectConfig? project, TwoTierRingLayout layout)
        {
            IReadOnlyDictionary<string, float> t = project?.OptimizationTargets ?? new Dictionary<string, float>();
            float profileValue = t.TryGetValue("CrossSectionProfile", out float pv) ? pv : 1f;
            CrossSectionProfile profile = profileValue < 0.5f ? CrossSectionProfile.SmoothTeardrop45 : CrossSectionProfile.Circular;
            float aspect = t.TryGetValue("CrossSectionAspect", out float av) && av > 0f ? av : 1.0f;
            float wall = t.TryGetValue("WallThicknessMm", out float wv) && wv > 0f ? wv : 1.8f;

            var outlets = new List<VascularPort>(layout.LowerAnglesDeg.Count + layout.UpperAnglesDeg.Count);
            foreach (float deg in layout.LowerAnglesDeg)
                outlets.Add(new VascularPort($"outlet_{outlets.Count + 1:D2}", TwoTierRingLayout.Cylindrical(layout.LowerRadius, deg, layout.MinZ),
                    Vector3.UnitZ, layout.OutletRadius, 1f, layout.OutletBoreLength, layout.OutletBoreLength));

            float tilt = layout.UpperTiltDeg * MathF.PI / 180f;
            for (int i = 0; i < layout.UpperAnglesDeg.Count; i++)
            {
                float deg = layout.UpperAnglesDeg[i];
                bool up = TwoTierRingLayout.UpperPointsUp(i);
                Vector3 outward = TwoTierRingLayout.Radial(deg) * MathF.Cos(tilt) + Vector3.UnitZ * (up ? MathF.Sin(tilt) : -MathF.Sin(tilt));
                outlets.Add(new VascularPort($"outlet_{outlets.Count + 1:D2}",
                    TwoTierRingLayout.Cylindrical(layout.OuterRadius, deg, up ? layout.UpperZUp : layout.UpperZDown), -outward, layout.OutletRadius, 1f, layout.OutletBoreLength, layout.OutletBoreLength));
            }

            var inlets = new[]
            {
                new VascularPort("inlet", new Vector3(layout.InletX, 0f, layout.InletZ), Vector3.UnitX, layout.InletRadius, outlets.Count, 5f)
            };

            float mouthX = -(layout.OuterRadius - 4f);
            var pocket = new ExtrudedPolygonKeepIn(Vector3.Zero, VascularFrame3.Identity, new[]
            {
                new Vector2(layout.InletX, -layout.PocketHalfWidth), new Vector2(mouthX, -layout.PocketMouthHalfWidth),
                new Vector2(-44f, -layout.PocketMouthHalfWidth), new Vector2(-44f, layout.PocketMouthHalfWidth),
                new Vector2(mouthX, layout.PocketMouthHalfWidth), new Vector2(layout.InletX, layout.PocketHalfWidth)
            }, layout.PocketMinZ, layout.PocketMaxZ);
            var keepIn = new UnionKeepInSdf(new ISdfKeepIn[]
            {
                new AnnularRingKeepIn(layout.InnerRadius, layout.OuterRadius, layout.MinZ, layout.MaxZ), pocket
            });

            var obstacles = new List<VascularObstacleSpec>();
            foreach ((Vector3 a, Vector3 b) in layout.Conduits)
                obstacles.Add(new VascularObstacleSpec($"Conduit_{obstacles.Count + 1}", new CylinderObstacleSdf(a, b, layout.ConduitRadius), layout.ObstacleClearance));
            foreach (float deg in layout.BoltAnglesDeg)
                obstacles.Add(new VascularObstacleSpec($"Bolt_{obstacles.Count + 1}", new CylinderObstacleSdf(
                    TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, 0f), TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, 75f),
                    layout.BoltKeepOutRadius), layout.ObstacleClearance));
            if (layout.HasRib)
            {
                Vector3 radial = TwoTierRingLayout.Radial(layout.RibAngleDeg);
                var frame = new VascularFrame3(radial, Vector3.Cross(Vector3.UnitZ, radial));
                const float RibMaxZ = 80f;
                obstacles.Add(new VascularObstacleSpec("Rib", new OrientedBoxObstacleSdf(
                    radial * 60f + Vector3.UnitZ * (0.5f * (layout.RibMinZ + RibMaxZ)),
                    new Vector3(40f, 0.5f * layout.RibThickness, 0.5f * (RibMaxZ - layout.RibMinZ)), frame), layout.RibClearance));
            }

            return new VascularProblemSpec(
                Name: "TwoTierRing",
                Inlets: inlets,
                Outlets: outlets,
                KeepIn: keepIn,
                Obstacles: obstacles,
                CostModifiers: Array.Empty<ISdfCostModifier>(),
                CrossSection: CrossSectionSpec.Create(profile, Vector3.UnitZ, aspect),
                WallThicknessEvaluator: r => Math.Clamp(wall + 0.25f * MathF.Max(0f, r - 1.8f), wall, wall + 1.4f),
                Limits: VascularHardLimits.Default with { MinChannelRadiusMm = MathF.Min(VascularHardLimits.Default.MinChannelRadiusMm, 0.8f * layout.OutletRadius) },
                RoutingUpAxis: Vector3.UnitZ);
        }

        /// <summary>Maps the DNA parameters (missing ones fall back to the kernel defaults).</summary>
        public static VascularSynthesisOptions ToOptions(IReadOnlyDictionary<string, float> p, ProjectConfig? project = null)
        {
            ArgumentNullException.ThrowIfNull(p);
            VascularSynthesisOptions d = VascularSynthesisOptions.Default;
            float Get(string name, float fallback) => p.TryGetValue(name, out float v) && float.IsFinite(v) ? v : fallback;
            return new VascularSynthesisOptions(
                BranchingAlpha: Get("BranchingAlpha", d.BranchingAlpha),
                TargetBranchAngleDeg: Get("TargetBranchAngleDeg", d.TargetBranchAngleDeg),
                MinBendRadiusRatio: Get("MinBendRadiusRatio", d.MinBendRadiusRatio),
                PathBalanceWeight: Get("PathBalanceWeight", d.PathBalanceWeight),
                MurrayExponent: Get("MurrayExponent", d.MurrayExponent),
                BaseChannelScale: Get("BaseChannelScale", d.BaseChannelScale),
                ObstacleOverpassBias: Get("ObstacleOverpassBias", d.ObstacleOverpassBias),
                HydraulicBalanceGain: Get("HydraulicBalanceGain", d.HydraulicBalanceGain),
                ResidualThroatTilt: Get("ResidualThroatTilt", d.ResidualThroatTilt),
                AdditivePreBalancing: project?.OptimizationTargets == null
                    || !project.OptimizationTargets.TryGetValue("AdditivePreBalancing", out float mode) || mode > 0.5f);
        }
    }
}
