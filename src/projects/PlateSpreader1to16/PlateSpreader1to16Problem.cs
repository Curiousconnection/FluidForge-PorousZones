using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.PlateSpreader1to16
{
    /// <summary>
    /// Problem adapter of <c>PlateSpreader1to16</c> -- the ONLY file a new vascular part has to change (steps 2 and 3 of
    /// docs/vascular-routing.md): it declares ports, keep-in build space and keep-out obstacles as a pure-C#
    /// <see cref="VascularProblemSpec"/> and maps the project DNA parameters onto <see cref="VascularSynthesisOptions"/>.
    /// The routing kernel (<c>FluidForge.Kernels.Vascular</c>) is never edited per part.
    /// <para>Part: 1-to-16 spreader plate (140 x 120 x 32 mm, inlet on the -X face, 16 outlets over the bottom face,
    /// three pillars), identical to the kernel's reference domain 3. Created with new-project.ps1 -Template Vascular3D.</para>
    /// </summary>
    public static class PlateSpreader1to16Problem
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

            // 1. Ports: one inlet on the -X face, 16 outlets spread over an irregular 4 x 4 area grid on the bottom face
            //    (deterministic jitter, so a multi-level tree is required).
            var inlets = new[] { new VascularPort("inlet", new Vector3(0f, 0f, 16f), Vector3.UnitX, 6.0f, FlowWeight: 16.0f, StraightLeadInMm: 4.0f) };
            float[] xs = { 40f, 68f, 96f, 124f };
            float[] ys = { -45f, -15f, 15f, 45f };
            float[] jx = { 0f, 4f, -3f, 2f, -4f, 1f, 3f, -2f, 2f, -3f, 0f, 4f, -1f, 3f, -4f, 1f };
            float[] jy = { 3f, -2f, 4f, -3f, -1f, 3f, -4f, 2f, 4f, 0f, -3f, 1f, -2f, 4f, 2f, -3f };
            var outlets = new List<VascularPort>(16);
            int k = 0;
            foreach (float x in xs)
                foreach (float y in ys)
                {
                    outlets.Add(new VascularPort($"outlet_{k + 1:D2}", new Vector3(x + jx[k], y + jy[k], 0f), Vector3.UnitZ, 1.8f, FlowWeight: 1.0f, StraightLeadInMm: 3.0f));
                    k++;
                }

            // 2. Keep-in: flat 140 x 120 x 32 mm plate; 3. keep-out: three through-pillars (2 mm clearance).
            var keepIn = new AxisAlignedBoxKeepIn(new Vector3(0f, -60f, 0f), new Vector3(140f, 60f, 32f));
            var obstacles = new VascularObstacleSpec[]
            {
                new("Pillar_A", new CylinderObstacleSdf(new Vector3(54f, 30f, 0f), new Vector3(54f, 30f, 32f), 6.0f), 2.0f),
                new("Pillar_B", new CylinderObstacleSdf(new Vector3(82f, -30f, 0f), new Vector3(82f, -30f, 32f), 6.0f), 2.0f),
                new("Pillar_C", new CylinderObstacleSdf(new Vector3(110f, 0f, 0f), new Vector3(110f, 0f, 32f), 5.0f), 2.0f)
            };

            return new VascularProblemSpec(
                Name: "PlateSpreader1to16",
                Inlets: inlets,
                Outlets: outlets,
                KeepIn: keepIn,
                Obstacles: obstacles,
                CostModifiers: Array.Empty<ISdfCostModifier>(),
                CrossSection: CrossSectionSpec.Create(profile, Vector3.UnitZ, aspect),
                WallThicknessEvaluator: r => Math.Clamp(wall + 0.25f * MathF.Max(0f, r - 1.8f), wall, wall + 1.7f),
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
