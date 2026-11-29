using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Role of a node inside a <see cref="VascularTopologyGraph"/>.
    /// </summary>
    public enum VascularNodeKind
    {
        Inlet = 0,
        Outlet = 1,
        Junction = 2
    }

    /// <summary>
    /// General graph node supporting both trees and cyclic flow networks.
    /// </summary>
    public sealed record VascularGraphNode(
        int Id,
        VascularNodeKind Kind,
        Vector3 Position,
        Vector3 Tangent,
        int PortIndex,
        float FlowWeight,
        IReadOnlyList<int> IncidentEdgeIds);

    /// <summary>
    /// Directed vascular channel edge with sampled centerline, fluid radii, and end-circular fade masks.
    /// </summary>
    public sealed record VascularGraphEdge(
        int Id,
        int StartNodeId,
        int EndNodeId,
        float FlowWeight,
        float StartRadiusMm,
        float EndRadiusMm,
        float TargetLengthMm,
        IReadOnlyList<Vector3> Points,
        IReadOnlyList<float> RadiiMm,
        IReadOnlyList<float> EndCircularFades)
    {
        /// <summary>Channel radius between the end tapers; 0 = middle sample of <see cref="RadiiMm"/>.</summary>
        public float NominalRadiusMm { get; init; }

        /// <summary>Length at the end with exactly <see cref="EndRadiusMm"/> (<see cref="VascularPort.FixedBoreMm"/>).</summary>
        public float EndBoreMm { get; init; }
    }

    /// <summary>
    /// General 3D vascular topology graph (tree or cyclic network).
    /// </summary>
    public sealed record VascularTopologyGraph(
        IReadOnlyList<VascularGraphNode> Nodes,
        IReadOnlyList<VascularGraphEdge> Edges,
        bool IsTree);

    /// <summary>
    /// Domain-agnostic continuous design parameters driving topology synthesis, spline energy, and hydraulics.
    /// </summary>
    public sealed record VascularSynthesisOptions(
        float BranchingAlpha = 0.65f,
        float TargetBranchAngleDeg = 75.0f,
        float MinBendRadiusRatio = 1.6f,
        float PathBalanceWeight = 0.25f,
        float MurrayExponent = 2.7f,
        float BaseChannelScale = 1.0f,
        float ObstacleOverpassBias = 0.0f,
        float HydraulicBalanceGain = 0.35f,
        float ResidualThroatTilt = 0.0f,
        bool AdditivePreBalancing = true)
    {
        public static VascularSynthesisOptions Default { get; } = new();
    }

    /// <summary>
    /// Single hard-gate evaluation result with continuous normalized margin (<c>&gt;= 0</c> means passed)
    /// and the world position of the worst measured value (diagnostics / failure localisation).
    /// </summary>
    public readonly record struct VascularGateResult(
        string Name,
        float Value,
        float Limit,
        bool Passed,
        float NormalizedMargin,
        Vector3 Location = default);

    /// <summary>
    /// Comprehensive pre-CFD geometric quality report containing all 10 hard-gate measurements,
    /// soft flow-quality diagnostics, and overall feasibility summary.
    /// </summary>
    public sealed record VascularQualityReport(
        float MinKeepInClearanceMm,
        float MinObstacleClearanceMm,
        int SelfIntersectionCount,
        int UnintendedCrossOrMergeCount,
        int SliverGapCount,
        float MinUnbundledGapMm,
        float MinBranchRadiusMm,
        float MaxTaperSlope,
        float MinBendRadiusRatio,
        float MaxJunctionTurnAngleDeg,
        float MinBifurcationAngleDeg,
        float MaxBifurcationAngleDeg,
        float NormalizedTortuosity,
        float MaxExcessTurnAngleDeg,
        float TotalLengthMm,
        float EstimatedFluidVolumeMm3,
        float MeanBifurcationDistanceMm,
        float MeanPairwiseSpreadMm,
        IReadOnlyList<VascularGateResult> Gates,
        bool IsFeasible,
        float MinHardMargin);

    /// <summary>
    /// Complete synthesized vascular network with quality evaluation and 1D hydraulic predictions.
    /// </summary>
    public sealed record VascularNetwork(
        VascularTopologyGraph Graph,
        VascularQualityReport Quality,
        float PredictedPressureDropPa,
        float PredictedFlowImbalanceCv,
        VascularChannelReynolds ChannelReynolds = default);

    /// <summary>
    /// Smallest and largest channel Reynolds number of the 1D calculation (length average per channel) and the flow parameter
    /// <c>density * volume flow / viscosity</c> in meters they belong to.
    /// </summary>
    public readonly record struct VascularChannelReynolds(float Min, float Max, float FlowParameterM)
    {
        public static VascularChannelReynolds From(VascularHydraulicResult result, VascularFluidProperties fluid)
        {
            if (result.EdgeReynolds is not { Length: > 0 } re) return default;
            float min = float.PositiveInfinity, max = 0f;
            foreach (float r in re) { min = System.MathF.Min(min, r); max = System.MathF.Max(max, r); }
            return new VascularChannelReynolds(min, max, fluid.DensityKgM3 * fluid.TotalVolumeFlowM3s / fluid.DynamicViscosityPaS);
        }
    }
}
