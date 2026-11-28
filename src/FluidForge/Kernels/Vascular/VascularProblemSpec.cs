using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// General 3D vascular boundary port descriptor (inlet or outlet).
    /// </summary>
    public readonly record struct VascularPort(
        string Name,
        Vector3 Position,
        Vector3 InwardTangent,
        float RadiusMm,
        float FlowWeight = 1.0f,
        float StraightLeadInMm = 0.0f);

    /// <summary>
    /// Named keep-out obstacle with its required minimum clearance margin.
    /// </summary>
    public readonly record struct VascularObstacleSpec(
        string Name,
        ISdfObstacle Sdf,
        float RequiredClearanceMm);

    /// <summary>
    /// Hard pre-CFD physical, mesh, and printability limits (Single Source of Truth).
    /// Flow-quality heuristics (bifurcation / junction-turn angles, excess turn angle, tortuosity) are intentionally
    /// excluded: they are soft optimization energies plus real 1D/CFD losses. Junction validity is purely geometric
    /// (tubes must be separated by <see cref="MinUnbundledGapMm"/> outside the junction blend zone).
    /// </summary>
    public sealed record VascularHardLimits(
        float MinKeepInClearanceMm = 0.0f,
        float MinUnbundledGapMm = 1.5f,
        float MinChannelRadiusMm = 1.5f,
        float MaxTaperSlope = 0.35f,
        float MinBendRadiusRatio = 0.65f,
        float MinFluidVolumeMm3 = 0.0f,
        float MaxFluidVolumeMm3 = float.PositiveInfinity)
    {
        public static VascularHardLimits Default { get; } = new();
    }

    /// <summary>
    /// Declarative, domain-agnostic 3D vascular routing problem specification.
    /// </summary>
    public sealed record VascularProblemSpec(
        string Name,
        IReadOnlyList<VascularPort> Inlets,
        IReadOnlyList<VascularPort> Outlets,
        ISdfKeepIn KeepIn,
        IReadOnlyList<VascularObstacleSpec> Obstacles,
        IReadOnlyList<ISdfCostModifier> CostModifiers,
        CrossSectionSpec CrossSection,
        Func<float, float> WallThicknessEvaluator,
        VascularHardLimits Limits,
        Vector3 RoutingUpAxis)
    {
        /// <summary>
        /// Evaluates the structural wall thickness for a channel of fluid radius <paramref name="fluidRadiusMm"/>.
        /// </summary>
        public float EvaluateWallThickness(float fluidRadiusMm)
            => WallThicknessEvaluator != null ? MathF.Max(0f, WallThicknessEvaluator(fluidRadiusMm)) : 0f;

        /// <summary>
        /// Evaluates the directional outer envelope radius (fluid cross-section radius plus wall thickness)
        /// in world direction <paramref name="dirWorld"/> for centerline <paramref name="tangent"/>.
        /// </summary>
        public float EvaluateOuterRadius(
            float fluidRadiusMm,
            Vector3 dirWorld,
            Vector3 tangent,
            float endFade = 1.0f)
            => CrossSection.Radius(fluidRadiusMm, dirWorld, tangent, endFade) + EvaluateWallThickness(fluidRadiusMm);
    }
}
