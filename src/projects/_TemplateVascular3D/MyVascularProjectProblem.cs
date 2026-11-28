using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.MyVascularProject
{
    /// <summary>
    /// Problem adapter of <c>MyVascularProject</c> -- the ONLY file a new vascular part has to change (steps 2 and 3 of
    /// docs/vascular-routing.md): it declares ports, keep-in build space and keep-out obstacles as a pure-C#
    /// <see cref="VascularProblemSpec"/> and maps the project DNA parameters onto <see cref="VascularSynthesisOptions"/>.
    /// The routing kernel (<c>FluidForge.Kernels.Vascular</c>) is never edited per part.
    /// <para>Template default: a 1-to-6 box cooling manifold (120 x 90 x 42 mm, inlet on the -X face, six outlets on the
    /// bottom face, three pillars and one cross bar), identical to the kernel's reference domain 2.</para>
    /// </summary>
    public static class MyVascularProjectProblem
    {
        /// <summary>Optimizable DNA parameters read from <c>project.json</c> (all continuous, all optional).</summary>
        public static readonly string[] DnaParameterNames =
        {
            "BranchingAlpha", "TargetBranchAngleDeg", "MinBendRadiusRatio", "PathBalanceWeight", "MurrayExponent",
            "BaseChannelScale", "ObstacleOverpassBias", "HydraulicBalanceGain", "ResidualThroatTilt"
        };

        /// <summary>Builds the routing problem. <c>OptimizationTargets</c>: <c>CrossSectionProfile</c> (1 = circular,
        /// 0 = 45° teardrop), <c>CrossSectionAspect</c>, <c>WallThicknessMm</c> (minimum wall).</summary>
        public static VascularProblemSpec BuildSpec(ProjectConfig? project)
        {
            IReadOnlyDictionary<string, float> t = project?.OptimizationTargets ?? new Dictionary<string, float>();
            float profileValue = t.TryGetValue("CrossSectionProfile", out float pv) ? pv : 1f;
            CrossSectionProfile profile = profileValue < 0.5f ? CrossSectionProfile.SmoothTeardrop45 : CrossSectionProfile.Circular;
            float aspect = t.TryGetValue("CrossSectionAspect", out float av) && av > 0f ? av : 1.0f;
            float wall = t.TryGetValue("WallThicknessMm", out float wv) && wv > 0f ? wv : 2.0f;

            // 1. Ports: position on the keep-in surface, inward tangent, fluid radius, flow share, straight lead-in.
            var inlets = new[] { new VascularPort("inlet", new Vector3(0f, 0f, 21f), Vector3.UnitX, 5.5f, FlowWeight: 6.0f, StraightLeadInMm: 4.0f) };
            var outlets = new List<VascularPort>(6);
            int k = 1;
            foreach (float x in new[] { 45f, 78f, 105f })
                foreach (float y in new[] { -28f, 28f })
                    outlets.Add(new VascularPort($"outlet_{k++:D2}", new Vector3(x, y, 0f), Vector3.UnitZ, 2.2f, FlowWeight: 1.0f, StraightLeadInMm: 3.0f));

            // 2. Keep-in build space and 3. keep-out obstacles (name, signed distance field, required clearance in mm).
            var keepIn = new AxisAlignedBoxKeepIn(new Vector3(0f, -45f, 0f), new Vector3(120f, 45f, 42f));
            var obstacles = new VascularObstacleSpec[]
            {
                new("Pillar_1", new CylinderObstacleSdf(new Vector3(35f, 0f, 0f), new Vector3(35f, 0f, 42f), 7.0f), 2.0f),
                new("Pillar_2", new CylinderObstacleSdf(new Vector3(65f, 14f, 0f), new Vector3(65f, 14f, 42f), 7.0f), 2.0f),
                new("Pillar_3", new CylinderObstacleSdf(new Vector3(65f, -18f, 0f), new Vector3(65f, -18f, 42f), 7.0f), 2.0f),
                new("Crossbar", new CapsuleObstacleSdf(new Vector3(88f, -15f, 16f), new Vector3(88f, 15f, 16f), 4.5f), 2.0f)
            };

            return new VascularProblemSpec(
                Name: "MyVascularProject",
                Inlets: inlets,
                Outlets: outlets,
                KeepIn: keepIn,
                Obstacles: obstacles,
                CostModifiers: Array.Empty<ISdfCostModifier>(),
                CrossSection: CrossSectionSpec.Create(profile, Vector3.UnitZ, aspect),
                WallThicknessEvaluator: r => Math.Clamp(wall + 0.25f * MathF.Max(0f, r - 2.2f), wall, wall + 1.8f),
                Limits: VascularHardLimits.Default,
                RoutingUpAxis: Vector3.UnitZ);
        }

        /// <summary>Maps the DNA parameters (missing ones fall back to the kernel defaults); <c>OptimizationTargets.AdditivePreBalancing</c>
        /// (1 = additive radius pre-balancing, default; 0 = former rebuild) switches the pre-balancing mode.</summary>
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
