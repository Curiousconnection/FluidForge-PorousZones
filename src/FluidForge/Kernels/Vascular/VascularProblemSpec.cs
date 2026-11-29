using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// General 3D vascular boundary port descriptor (inlet or outlet). <c>FixedBoreMm</c> &gt; 0 (outlets only): the last
    /// <c>FixedBoreMm</c> of the channel have exactly the port radius and pre-balancing throttles the channel upstream of it;
    /// 0: pre-balancing may change the radius of the port opening itself.
    /// </summary>
    public readonly record struct VascularPort(
        string Name,
        Vector3 Position,
        Vector3 InwardTangent,
        float RadiusMm,
        float FlowWeight = 1.0f,
        float StraightLeadInMm = 0.0f,
        float FixedBoreMm = 0.0f);

    /// <summary>
    /// Port opening rule (single source of truth for the evaluator and the spline optimizer). A port sits on the keep-in
    /// surface; its straight bore crosses that surface in the port opening. A port tilted by θ against the surface normal
    /// has a bore whose own envelope (outer radius R) lies partly outside the keep-in near the opening (on a plane by
    /// <c>R·sinθ − s·cosθ</c> at depth s, on curved walls more, because the normal turns along the bore). Inside the port
    /// entry zone exactly this deficit of the ideal straight bore is credited — evaluated with the keep-in SDF itself at the
    /// ideal bore point, so it is exact for any surface — and nothing more: a channel that bends towards the wall still
    /// fails. For a normal port the deficit is negative, i.e. the rule equals the plain clearance check.
    /// A port position up to <see cref="SurfaceToleranceMm"/> off the surface (float noise on curved or rotated
    /// surfaces) is tolerated; a port deliberately placed further outside still fails.
    /// </summary>
    public readonly record struct VascularPortOpening(Vector3 Position, Vector3 Tangent, float CosTilt, float SinTilt, float SurfaceDistanceMm, ISdfKeepIn? KeepIn)
    {
        public const float SurfaceToleranceMm = 0.05f;

        public static VascularPortOpening Create(VascularPort port, ISdfKeepIn? keepIn)
        {
            Vector3 t = port.InwardTangent.LengthSquared() > 1e-8f ? Vector3.Normalize(port.InwardTangent) : Vector3.UnitZ;
            if (keepIn == null) return new VascularPortOpening(port.Position, t, 1f, 0f, 0f, null);
            float d = keepIn.EvaluateDistanceAndGradient(port.Position, out Vector3 n);
            float c = Math.Clamp(Vector3.Dot(n, t), -1f, 1f);
            return new VascularPortOpening(port.Position, t, c, MathF.Sqrt(MathF.Max(0f, 1f - c * c)), d, keepIn);
        }

        /// <summary>Depth of <paramref name="pos"/> along the port axis (positive into the part).</summary>
        public float Depth(Vector3 pos) => Vector3.Dot(pos - Position, Tangent);

        /// <summary>
        /// Keep-in deficit <c>R·sinθ(q) − d(q)</c> of the ideal straight bore (outer radius <paramref name="outerRadiusMm"/>) at the
        /// bore point q at <paramref name="depthMm"/>, plus the position tolerance (credited only while the bore is still
        /// entering, so a normal port gets it within <see cref="SurfaceToleranceMm"/> of the opening only).
        /// <paramref name="targetMarginMm"/> is the optimizer's safety buffer: along a straight tilted bore the clearance is
        /// zero by construction, so a buffer target there is unreachable and its penalty would bend the lead-in towards the
        /// wall; the buffer is therefore credited for tilted ports (fades in over the first ~6° of tilt, zero for normal
        /// ports). The evaluator uses no margin.
        /// </summary>
        public float Allowance(float outerRadiusMm, float depthMm, float targetMarginMm = 0f)
        {
            if (KeepIn == null) return 0f;
            float deficit = BoreDeficit(outerRadiusMm, MathF.Max(0f, depthMm));
            float outside = MathF.Max(0f, -SurfaceDistanceMm - SurfaceToleranceMm);   // a port placed outside the surface earns nothing
            return MathF.Max(0f, deficit - outside + SurfaceToleranceMm + targetMarginMm * MathF.Min(1f, SinTilt / 0.1f));
        }

        /// <summary>Evaluator measure (<c>R·sinθ − d</c>, positive = envelope outside) of the ideal straight bore at depth <paramref name="depthMm"/>.</summary>
        public float BoreDeficit(float outerRadiusMm, float depthMm)
        {
            if (KeepIn == null) return float.NegativeInfinity;
            float d = KeepIn.EvaluateDistanceAndGradient(Position + depthMm * Tangent, out Vector3 n);
            float c = Math.Clamp(Vector3.Dot(n, Tangent), -1f, 1f);
            return outerRadiusMm * MathF.Sqrt(MathF.Max(0f, 1f - c * c)) - d;
        }

        /// <summary>
        /// Depth at which the ideal straight bore has fully entered the keep-in (deficit ≤ 0), sampled every 0.25 mm up to
        /// 4 R; 0 for a normal port. Used for the straight bore length and the entry zone.
        /// </summary>
        public float FullEntryDepth(float outerRadiusMm)
        {
            if (KeepIn == null || SinTilt < 0.02f) return 0f;
            float max = 4f * outerRadiusMm + 2f;
            for (float s = 0.25f; s <= max; s += 0.25f)
                if (BoreDeficit(outerRadiusMm, s) <= 0f) return s;
            return max;
        }

        /// <summary>Arc length of the port entry zone: the straight lead-in, at least the length the tilted bore needs to fully enter.</summary>
        /// <remarks>Normal port: <c>max(lead, R)</c> as before; tilted: up to 1.5 R / cosθ (covers the longer entry on curved walls).</remarks>
        public float EntryLength(float leadInMm, float outerRadiusMm)
            => MathF.Max(leadInMm, outerRadiusMm / MathF.Max(0.5f, CosTilt) * (1f + 0.5f * MathF.Min(1f, SinTilt / 0.1f)));
    }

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
