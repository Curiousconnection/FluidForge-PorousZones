using System;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Cross-section profile mode for vascular channel sweeps.
    /// </summary>
    public enum CrossSectionProfile
    {
        /// <summary>0: C1-smooth 45-degree self-supporting teardrop (metal LPBF, large diameters).</summary>
        SmoothTeardrop45 = 0,

        /// <summary>1: Exact circle (default; FDM/PLA, SLS/MJF, SLA). <see cref="CrossSectionSpec.Aspect"/> is inactive.</summary>
        Circular = 1,

        /// <summary>2: Roof-less ellipse driven by <see cref="CrossSectionSpec.Aspect"/>.</summary>
        Elliptical = 2
    }

    /// <summary>
    /// Frame-invariant cross-section description handed through routing, evaluation, hydraulics, and sweeping.
    /// <see cref="Aspect"/> is forced to <c>1.0</c> for <see cref="CrossSectionProfile.Circular"/>.
    /// </summary>
    public readonly record struct CrossSectionSpec(
        CrossSectionProfile Profile,
        Vector3 BuildDirection,
        float Aspect)
    {
        /// <summary>
        /// Creates a normalized <see cref="CrossSectionSpec"/>.
        /// </summary>
        public static CrossSectionSpec Create(
            CrossSectionProfile profile,
            Vector3 buildDirection,
            float aspect = 1.0f)
        {
            Vector3 dir = buildDirection.LengthSquared() > 1e-8f
                ? Vector3.Normalize(buildDirection)
                : Vector3.UnitZ;
            float safeAspect = profile == CrossSectionProfile.Circular || !float.IsFinite(aspect)
                ? 1.0f
                : MathF.Max(0.25f, aspect);
            return new CrossSectionSpec(profile, dir, safeAspect);
        }

        /// <summary>
        /// Convenience factory for a circular cross-section.
        /// </summary>
        public static CrossSectionSpec Circular(Vector3? buildDirection = null)
            => Create(CrossSectionProfile.Circular, buildDirection ?? Vector3.UnitZ, 1.0f);

        /// <summary>
        /// True when <see cref="Aspect"/> has an effect on the cross-section geometry.
        /// </summary>
        public bool AspectIsActive => Profile != CrossSectionProfile.Circular;

        /// <summary>
        /// Conservative upper-bound radius multiplier over all directions (used for coarse bounding and spacing).
        /// </summary>
        public float MaxRadiusFactor => Profile switch
        {
            CrossSectionProfile.Circular => 1.0f,
            CrossSectionProfile.Elliptical => MathF.Sqrt(MathF.Max(Aspect, 1.0f / Aspect)),
            _ => 1.42f * MathF.Sqrt(MathF.Max(Aspect, 1.0f / Aspect))
        };

        /// <summary>
        /// Evaluates the frame-invariant, everywhere C1-smooth cross-section radius in world direction
        /// <paramref name="dirWorld"/> for centerline tangent <paramref name="tangent"/>, seamlessly blending
        /// to a circle on segments aligned with <see cref="BuildDirection"/> or when <paramref name="endCircularFade"/> approaches 0.
        /// </summary>
        public float Radius(
            float fluidRadiusMm,
            Vector3 dirWorld,
            Vector3 tangent,
            float endCircularFade = 1.0f)
        {
            if (Profile == CrossSectionProfile.Circular)
                return fluidRadiusMm;

            Vector3 unitTan = tangent.LengthSquared() > 1e-8f
                ? Vector3.Normalize(tangent)
                : Vector3.UnitZ;
            Vector3 buildDir = BuildDirection.LengthSquared() > 1e-8f
                ? Vector3.Normalize(BuildDirection)
                : Vector3.UnitZ;

            float tanDotBuild = Math.Clamp(Vector3.Dot(unitTan, buildDir), -1f, 1f);
            Vector3 upProj = buildDir - tanDotBuild * unitTan;
            float upProjLen = upProj.Length();
            float horizWeight = upProjLen * Math.Clamp(endCircularFade, 0f, 1f);

            float safeAspect = MathF.Max(0.25f, Aspect);
            float sqrtAspect = MathF.Sqrt(safeAspect);
            float a = fluidRadiusMm / sqrtAspect;
            float b = fluidRadiusMm * sqrtAspect;

            float aEff = fluidRadiusMm + horizWeight * (a - fluidRadiusMm);
            float bEff = fluidRadiusMm + horizWeight * (b - fluidRadiusMm);

            if (upProjLen <= 1e-5f || horizWeight <= 1e-6f)
                return fluidRadiusMm;

            Vector3 upAxis = upProj / upProjLen;
            Vector3 unitDir = dirWorld.LengthSquared() > 1e-8f
                ? Vector3.Normalize(dirWorld)
                : upAxis;
            float cosUp = Math.Clamp(Vector3.Dot(unitDir, upAxis), -1f, 1f);
            float sinHoriz = MathF.Sqrt(MathF.Max(0f, 1f - cosUp * cosUp));

            float denomSq = MathF.Max(1e-6f, (bEff * sinHoriz) * (bEff * sinHoriz) + (aEff * cosUp) * (aEff * cosUp));
            float rEllipse = (aEff * bEff) / MathF.Sqrt(denomSq);

            if (Profile == CrossSectionProfile.Elliptical)
                return rEllipse;

            // Roof activates strictly above the exact 45-degree ellipse tangent point (0.0 mm equator jump, C1 smooth).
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
                // Exact ray-circle intersection with C1-tangent apex fillet centered at (0, zc).
                float disc = MathF.Max(0f, rf * rf - (zc * sinHoriz) * (zc * sinHoriz));
                rTeardrop = zc * cosUp + MathF.Sqrt(disc);
            }
            else
            {
                // Exact 45-degree tangent roof line x + z = c.
                rTeardrop = c / MathF.Max(1e-4f, sinHoriz + cosUp);
            }

            return rEllipse + horizWeight * (rTeardrop - rEllipse);
        }

        /// <summary>
        /// Evaluates the area factor <c>A / (pi * r^2)</c> and hydraulic-diameter factor <c>D_h / (2 * r)</c>
        /// for a channel whose tangent has build-direction projection weight <paramref name="horizWeight"/>
        /// (0 = aligned with build direction / circular, 1 = perpendicular to build direction).
        /// Uses 72-point polar quadrature.
        /// </summary>
        public (float AreaFactor, float HydraulicDiameterFactor) EvaluateSectionFactors(float horizWeight)
        {
            if (Profile == CrossSectionProfile.Circular)
                return (1.0f, 1.0f);

            const int N = 72;
            const float r = 1.0f;
            Vector3 b = BuildDirection.LengthSquared() > 1e-8f
                ? Vector3.Normalize(BuildDirection)
                : Vector3.UnitZ;
            Vector3 helper = MathF.Abs(b.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
            Vector3 horiz = Vector3.Normalize(Vector3.Cross(b, helper));

            float hw = Math.Clamp(horizWeight, 0f, 1f);
            Vector3 tangent = Vector3.Normalize(hw * horiz + MathF.Sqrt(MathF.Max(0f, 1f - hw * hw)) * b);

            Vector3 refAxis = MathF.Abs(tangent.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
            Vector3 e1 = Vector3.Normalize(Vector3.Cross(tangent, refAxis));
            Vector3 e2 = Vector3.Normalize(Vector3.Cross(tangent, e1));

            var rr = new float[N];
            float da = 2.0f * MathF.PI / N;
            for (int i = 0; i < N; i++)
            {
                float angle = da * i;
                Vector3 dir = MathF.Cos(angle) * e1 + MathF.Sin(angle) * e2;
                rr[i] = Radius(r, dir, tangent, 1.0f);
            }

            float area = 0f;
            float perim = 0f;
            float sinDa = MathF.Sin(da);
            float cosDa = MathF.Cos(da);
            for (int i = 0; i < N; i++)
            {
                float r0 = rr[i];
                float r1 = rr[(i + 1) % N];
                area += 0.5f * r0 * r1 * sinDa;
                float dx = r1 * cosDa - r0;
                float dy = r1 * sinDa;
                perim += MathF.Sqrt(dx * dx + dy * dy);
            }

            float areaFactor = area / MathF.PI;
            float dh = 4.0f * area / MathF.Max(1e-6f, perim);
            return (areaFactor, dh / 2.0f);
        }

        /// <summary>
        /// Builds a 5-point lookup table for fast tangent-dependent section factor evaluation.
        /// </summary>
        public SectionFactorTable BuildFactorTable() => new(this);

        /// <summary>
        /// Smooth fade mask (0 at circular port interfaces, 1 across interior printable sweeps).
        /// </summary>
        public static float EvaluateEndCircularFade(float u)
        {
            float clamped = Math.Clamp(u, 0f, 1f);
            float inletFade = SmoothStep(clamped / 0.12f);
            float outletFade = 1.0f - SmoothStep((clamped - 0.82f) / 0.18f);
            return inletFade * outletFade;
        }

        /// <summary>
        /// Cubic Hermite smoothstep <c>3t^2 - 2t^3</c> clamped to <c>[0, 1]</c>.
        /// </summary>
        public static float SmoothStep(float t)
        {
            float x = Math.Clamp(t, 0f, 1f);
            return x * x * (3.0f - 2.0f * x);
        }
    }

    /// <summary>
    /// 5-sample lookup table (<c>horizWeight</c> in <c>{0, 0.25, 0.5, 0.75, 1}</c>) for fast
    /// tangent-dependent cross-section area and hydraulic-diameter factor evaluation.
    /// </summary>
    public sealed class SectionFactorTable
    {
        private readonly CrossSectionProfile _profile;
        private readonly Vector3 _buildDirection;
        private readonly (float AreaFactor, float HydraulicDiameterFactor)[] _samples;

        public SectionFactorTable(CrossSectionSpec spec)
        {
            _profile = spec.Profile;
            _buildDirection = spec.BuildDirection.LengthSquared() > 1e-8f
                ? Vector3.Normalize(spec.BuildDirection)
                : Vector3.UnitZ;
            _samples = new (float, float)[5];
            for (int i = 0; i < 5; i++)
                _samples[i] = spec.EvaluateSectionFactors(i / 4.0f);
        }

        /// <summary>
        /// Linearly interpolates <c>(AreaFactor, HydraulicDiameterFactor)</c> for centerline <paramref name="tangent"/>.
        /// </summary>
        public (float AreaFactor, float HydraulicDiameterFactor) Sample(Vector3 tangent)
        {
            if (_profile == CrossSectionProfile.Circular)
                return (1.0f, 1.0f);

            Vector3 unitTan = tangent.LengthSquared() > 1e-8f
                ? Vector3.Normalize(tangent)
                : Vector3.UnitZ;
            float c = Math.Clamp(Vector3.Dot(unitTan, _buildDirection), -1f, 1f);
            float hw = MathF.Sqrt(MathF.Max(0f, 1f - c * c)) * 4.0f;
            int i0 = Math.Min(3, (int)hw);
            float f = hw - i0;
            var s0 = _samples[i0];
            var s1 = _samples[i0 + 1];
            return (
                s0.AreaFactor + f * (s1.AreaFactor - s0.AreaFactor),
                s0.HydraulicDiameterFactor + f * (s1.HydraulicDiameterFactor - s0.HydraulicDiameterFactor));
        }
    }
}
