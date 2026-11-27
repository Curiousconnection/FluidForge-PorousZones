using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using Leap71.ShapeKernel;
using PicoGK;
using KV = FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Thin PicoGK voxel bridge for <c>StatorCoolingRing</c> v5, delegating vascular sweeps and smooth
    /// junction blends to the general <see cref="VascularVoxelBuilder"/> while guaranteeing clean port
    /// overhangs past <c>X &lt; -108 mm</c> (inlet) and <c>Z &lt; 0 mm</c> (outlets) for planar trimming.
    /// </summary>
    public static class StatorCoolingRingTopologyBuilder
    {
        private const float DegToRad = StatorCoolingRingConstants.DegToRad;
        private const float OutletPortOverhangMm = StatorCoolingRingConstants.OutletKneeZMm + StatorCoolingRingConstants.PortOverhangMm;

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.GetOutletAnglesDeg" />
        public static IReadOnlyList<float> GetOutletAnglesDeg()
            => StatorCoolingRingVascularEngine.GetOutletAnglesDeg();

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.GetObstacleCapsules" />
        public static ObstacleCapsule[] GetObstacleCapsules()
            => StatorCoolingRingVascularEngine.GetObstacleCapsules();

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.SampleCubicHermite" />
        public static List<Vector3> SampleCubicHermite(
            Vector3 p0, Vector3 p1, Vector3 t0, Vector3 t1, int samples)
            => StatorCoolingRingVascularEngine.SampleCubicHermite(p0, p1, t0, t1, samples);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateLocalWallThicknessMm" />
        public static float EvaluateLocalWallThicknessMm(
            float fluidRadiusMm, StatorCoolingRingTargets targets, bool isInletNeck = false)
            => StatorCoolingRingVascularEngine.EvaluateLocalWallThicknessMm(fluidRadiusMm, targets, isInletNeck);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateTeardropCrossSectionRadius" />
        public static float EvaluateTeardropCrossSectionRadius(
            float fluidRadiusMm, float aspect, Vector3 dirWorld, Vector3 localZ, float endCircularFade = 1.0f)
            => StatorCoolingRingVascularEngine.EvaluateTeardropCrossSectionRadius(fluidRadiusMm, aspect, dirWorld, localZ, endCircularFade);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(IReadOnlyDictionary{string, float}, ProjectConfig?)" />
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            IReadOnlyDictionary<string, float> parameters, ProjectConfig? project = null)
            => StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(parameters, project);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(VascularNetwork, StatorCoolingRingParams, StatorCoolingRingTargets)" />
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            VascularNetwork network, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
            => StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(network, p, targets);

        /// <summary>Builds the complete PicoGK fluid voxel volume from a precomputed <see cref="VascularNetwork"/>.</summary>
        public static Voxels BuildFluidVolumeVoxels(
            VascularNetwork network, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
            => BuildTopologyVoxels(network, p, targets, includeWallOffset: false);

        /// <summary>Builds the complete PicoGK fluid voxel volume directly from parameters and targets.</summary>
        public static Voxels BuildFluidVolumeVoxels(StatorCoolingRingParams p, StatorCoolingRingTargets targets)
            => BuildTopologyVoxels(StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets), p, targets, includeWallOffset: false);

        /// <summary>Builds the outer solid shell voxels using locally scaled wall thicknesses.</summary>
        public static Voxels BuildLocalVariableOuterShellVoxels(
            VascularNetwork network, StatorCoolingRingParams p, StatorCoolingRingTargets targets)
            => BuildTopologyVoxels(network, p, targets, includeWallOffset: true);

        /// <summary>Builds the outer solid shell voxels directly from parameters and targets.</summary>
        public static Voxels BuildLocalVariableOuterShellVoxels(StatorCoolingRingParams p, StatorCoolingRingTargets targets)
            => BuildTopologyVoxels(StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets), p, targets, includeWallOffset: true);

        /// <summary>Builds the 13 fixed <see cref="FlowPort"/> definitions (1 radial inlet + 12 axial outlets).</summary>
        public static IReadOnlyList<FlowPort> BuildFlowPorts(StatorCoolingRingTargets targets)
        {
            var ports = new List<FlowPort>(StatorCoolingRingConstants.OutletCount + 1)
            {
                new("inlet",
                    new Vector3(StatorCoolingRingConstants.DefaultInletXMm, 0f, StatorCoolingRingConstants.DefaultInletZMm),
                    -Vector3.UnitX,
                    targets.InletRadiusMm)
            };

            IReadOnlyList<float> anglesDeg = GetOutletAnglesDeg();
            for (int k = 0; k < StatorCoolingRingConstants.OutletCount; k++)
            {
                float rad = anglesDeg[k] * DegToRad;
                Vector3 center = new(
                    targets.PitchCircleRadiusMm * MathF.Cos(rad),
                    targets.PitchCircleRadiusMm * MathF.Sin(rad),
                    0f);
                ports.Add(new FlowPort($"outlet_{k + 1:D2}", center, -Vector3.UnitZ, targets.OutletRadiusMm));
            }

            return ports;
        }

        private static Voxels BuildTopologyVoxels(
            VascularNetwork network,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets,
            bool includeWallOffset)
        {
            ArgumentNullException.ThrowIfNull(network);
            ArgumentNullException.ThrowIfNull(targets);

            KV.VascularTopologyGraph graph = network.KernelGraph
                ?? StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets).KernelGraph!;
            KV.VascularProblemSpec spec = network.KernelProblem
                ?? StatorCoolingRingVascularEngine.BuildProblemSpec(p, targets);

            // PortOverhangMm = 11 mm ensures all 12 outlets (at Z = 5 mm) cleanly pierce Z < 0 down to Z = -6 mm.
            var buildOpts = new VascularVoxelBuildOptions(
                PortOverhangMm: OutletPortOverhangMm,
                PolarSteps: 64,
                MaxRingSpacingMm: 0.65f,
                EnableSmoothJunctionBlends: true,
                FinalSmoothMm: includeWallOffset ? 0.0f : 0.45f,
                IncludeWallOffset: includeWallOffset);

            Voxels assembled = includeWallOffset
                ? VascularVoxelBuilder.BuildShellVoxels(graph, spec, buildOpts)
                : VascularVoxelBuilder.BuildFluidVoxels(graph, spec, buildOpts);

            try
            {
                // Straight radial inlet stub from X = -114 mm to X = -89 mm guarantees clean piercing of X < -108 mm
                // and exact inlet-neck wall thickness for SolidBuilder's G3/8" hex boss.
                float inletStartX = StatorCoolingRingConstants.DefaultInletXMm - StatorCoolingRingConstants.PortOverhangMm;
                float inletLen = (StatorCoolingRingConstants.DefaultInletSplitXMm + 1.0f) - inletStartX;
                float inletWall = includeWallOffset
                    ? EvaluateLocalWallThicknessMm(targets.InletRadiusMm, targets, isInletNeck: true)
                    : 0f;
                BaseCylinder inletPipe = new(
                    new LocalFrame(new Vector3(inletStartX, 0f, StatorCoolingRingConstants.DefaultInletZMm), Vector3.UnitX, Vector3.UnitZ),
                    inletLen,
                    targets.InletRadiusMm + inletWall);
                inletPipe.SetPolarSteps(96);
                inletPipe.SetLengthSteps(24);
                using Voxels inletVox = inletPipe.voxConstruct();
                ReplaceWithUnion(ref assembled, inletVox);
                return assembled;
            }
            catch
            {
                assembled.Dispose();
                throw;
            }
        }

        internal static void ReplaceWithUnion(ref Voxels target, Voxels add)
        {
            Voxels next = target.voxBoolAdd(add);
            target.Dispose();
            target = next;
        }

        internal static void ReplaceWithDifference(ref Voxels target, Voxels subtract)
        {
            Voxels next = target.voxBoolSubtract(subtract);
            target.Dispose();
            target = next;
        }
    }
}
