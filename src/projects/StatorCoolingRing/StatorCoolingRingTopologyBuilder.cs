using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk.InternalFlow;
using Leap71.ShapeKernel;
using PicoGK;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Slim PicoGK voxel bridge for <c>StatorCoolingRing</c> v4.1, sweeping each edge in <see cref="VascularTree.Edges"/>
    /// exactly once with an analytical Wang et al. (2008) double-reflection rotation-minimizing frame (RMF)
    /// closed mesh sweeper and 45-degree <c>SmoothTeardrop45</c> cross-sections, delegating pure-C# vascular
    /// synthesis to <see cref="StatorCoolingRingVascularEngine"/>.
    /// </summary>
    public static class StatorCoolingRingTopologyBuilder
    {
        private const float DegToRad = StatorCoolingRingConstants.DegToRad;

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.GetOutletAnglesDeg" />
        public static IReadOnlyList<float> GetOutletAnglesDeg()
            => StatorCoolingRingVascularEngine.GetOutletAnglesDeg();

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.GetObstacleCapsules" />
        public static ObstacleCapsule[] GetObstacleCapsules()
            => StatorCoolingRingVascularEngine.GetObstacleCapsules();

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.SampleCubicHermite" />
        public static List<Vector3> SampleCubicHermite(
            Vector3 p0,
            Vector3 p1,
            Vector3 t0,
            Vector3 t1,
            int samples)
            => StatorCoolingRingVascularEngine.SampleCubicHermite(p0, p1, t0, t1, samples);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateLocalWallThicknessMm" />
        public static float EvaluateLocalWallThicknessMm(
            float fluidRadiusMm,
            StatorCoolingRingTargets targets,
            bool isInletNeck = false)
            => StatorCoolingRingVascularEngine.EvaluateLocalWallThicknessMm(fluidRadiusMm, targets, isInletNeck);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateTeardropCrossSectionRadius" />
        public static float EvaluateTeardropCrossSectionRadius(
            float fluidRadiusMm,
            float aspect,
            Vector3 dirWorld,
            Vector3 localZ,
            float endCircularFade = 1.0f)
            => StatorCoolingRingVascularEngine.EvaluateTeardropCrossSectionRadius(fluidRadiusMm, aspect, dirWorld, localZ, endCircularFade);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(IReadOnlyDictionary{string, float}, ProjectConfig?)" />
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            IReadOnlyDictionary<string, float> parameters,
            ProjectConfig? project = null)
            => StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(parameters, project);

        /// <inheritdoc cref="StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(VascularNetwork, StatorCoolingRingParams, StatorCoolingRingTargets)" />
        public static StatorCoolingRingPackagingReport EvaluateAnalyticalPackaging(
            VascularNetwork network,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
            => StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(network, p, targets);

        /// <summary>
        /// Builds the complete PicoGK fluid voxel volume from a precomputed <see cref="VascularNetwork"/>.
        /// </summary>
        public static Voxels BuildFluidVolumeVoxels(
            VascularNetwork network,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
            => BuildTopologyVoxels(network, p, targets, includeWallOffset: false);

        /// <summary>
        /// Builds the complete PicoGK fluid voxel volume directly from parameters and targets.
        /// </summary>
        public static Voxels BuildFluidVolumeVoxels(
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            VascularNetwork network = StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets);
            return BuildTopologyVoxels(network, p, targets, includeWallOffset: false);
        }

        /// <summary>
        /// Builds the outer solid shell voxels using locally scaled wall thicknesses and 45-degree teardrop envelopes.
        /// </summary>
        public static Voxels BuildLocalVariableOuterShellVoxels(
            VascularNetwork network,
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
            => BuildTopologyVoxels(network, p, targets, includeWallOffset: true);

        /// <summary>
        /// Builds the outer solid shell voxels directly from parameters and targets.
        /// </summary>
        public static Voxels BuildLocalVariableOuterShellVoxels(
            StatorCoolingRingParams p,
            StatorCoolingRingTargets targets)
        {
            VascularNetwork network = StatorCoolingRingVascularEngine.BuildVascularNetwork(p, targets);
            return BuildTopologyVoxels(network, p, targets, includeWallOffset: true);
        }

        /// <summary>
        /// Builds the 13 fixed <see cref="FlowPort"/> definitions (1 radial inlet + 12 axial outlets).
        /// </summary>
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

            // 1. Fixed straight radial inlet stub at Z = DefaultInletZMm (20.0 mm)
            float inletStartX = StatorCoolingRingConstants.DefaultInletXMm - StatorCoolingRingConstants.PortOverhangMm;
            float inletLen = (StatorCoolingRingConstants.DefaultInletSplitXMm + 1.0f) - inletStartX;
            float inletWall = includeWallOffset ? EvaluateLocalWallThicknessMm(targets.InletRadiusMm, targets, isInletNeck: true) : 0f;
            LocalFrame inletFrame = new(
                new Vector3(inletStartX, 0f, StatorCoolingRingConstants.DefaultInletZMm),
                Vector3.UnitX,
                Vector3.UnitZ);
            BaseCylinder inletPipe = new(inletFrame, inletLen, targets.InletRadiusMm + inletWall);
            inletPipe.SetPolarSteps(96);
            inletPipe.SetLengthSteps(32);
            Voxels assembled = inletPipe.voxConstruct();

            try
            {
                VascularTree tree = network.Tree;
                CrossSectionSpec section = targets.Section(p);

                // 2. Sweep EVERY edge in VascularTree.Edges exactly ONCE via analytical double-reflection RMF mesh sweeper
                foreach (VascularTreeEdge edge in tree.Edges)
                {
                    bool isTerminal = tree.Nodes[edge.ChildNodeId].Kind == VascularTreeNodeKind.OutletTerminal;
                    BuildEdgeSweepData(edge, isTerminal, targets, out List<Vector3> pts, out List<float> radii, out List<float> fades);
                    if (pts.Count < 2)
                        continue;

                    using Voxels edgeVox = ConstructSweptTeardropVoxels(
                        pts,
                        radii,
                        fades,
                        polarSteps: 72,
                        section: section,
                        targets: targets,
                        includeWallOffset: includeWallOffset);
                    ReplaceWithUnion(ref assembled, edgeVox);
                }

                // 3. Strictly inscribed anti-pinhole seam core at Bifurcation / InletRoot nodes (zero external protrusion)
                var seamCoreLattice = new Lattice();
                bool hasSeamCores = false;
                float sqrtAspect = MathF.Sqrt(MathF.Max(0.25f, section.Aspect));
                float inscribedScale = 0.78f * MathF.Min(sqrtAspect, 1.0f / sqrtAspect);

                foreach (VascularTreeNode node in tree.Nodes)
                {
                    if (node.Kind == VascularTreeNodeKind.OutletTerminal)
                        continue;

                    float rNodeFluid = float.PositiveInfinity;
                    if (node.ParentEdgeId >= 0 && node.ParentEdgeId < tree.Edges.Count)
                    {
                        VascularTreeEdge pe = tree.Edges[node.ParentEdgeId];
                        if (pe.Radii.Count > 0)
                            rNodeFluid = MathF.Min(rNodeFluid, pe.Radii[^1]);
                    }
                    foreach (int ceId in node.ChildEdgeIds)
                    {
                        if (ceId >= 0 && ceId < tree.Edges.Count && tree.Edges[ceId].Radii.Count > 0)
                            rNodeFluid = MathF.Min(rNodeFluid, tree.Edges[ceId].Radii[0]);
                    }
                    if (!float.IsFinite(rNodeFluid) || rNodeFluid <= 0f)
                        continue;

                    float rCoreFluid = rNodeFluid * inscribedScale;
                    float rCore = includeWallOffset
                        ? rCoreFluid + 0.80f * EvaluateLocalWallThicknessMm(rNodeFluid, targets)
                        : rCoreFluid;
                    float halfOverlap = 0.20f * rNodeFluid;

                    Vector3 dir = node.Tangent.LengthSquared() > 1e-6f ? Vector3.Normalize(node.Tangent) : Vector3.UnitX;
                    seamCoreLattice.AddBeam(node.Position - halfOverlap * dir, node.Position + halfOverlap * dir, rCore, rCore, true);
                    hasSeamCores = true;
                }

                if (hasSeamCores)
                {
                    using Voxels seamCoreVox = new(seamCoreLattice);
                    ReplaceWithUnion(ref assembled, seamCoreVox);
                }

                // 4. Moderate fillet on internal fluid volume only (printable solid gets its own closing + smoothing in SolidBuilder)
                if (!includeWallOffset)
                {
                    Voxels filleted = assembled.voxSmoothen(0.45f);
                    assembled.Dispose();
                    assembled = filleted;
                }

                return assembled;
            }
            catch
            {
                assembled.Dispose();
                throw;
            }
        }

        private static void BuildEdgeSweepData(
            VascularTreeEdge edge,
            bool isTerminal,
            StatorCoolingRingTargets targets,
            out List<Vector3> points,
            out List<float> radii,
            out List<float> fades)
        {
            const int ExtensionSteps = 12;
            int n = edge.Points.Count;
            int cap = isTerminal ? n + ExtensionSteps : n;
            points = new List<Vector3>(cap);
            radii = new List<float>(cap);
            fades = new List<float>(cap);

            for (int s = 0; s < n; s++)
            {
                points.Add(edge.Points[s]);
                radii.Add(edge.Radii[s]);
                fades.Add(edge.EndCircularFades[s]);
            }

            if (isTerminal)
            {
                Vector3 knee = edge.Points[^1];
                float zEnd = -StatorCoolingRingConstants.PortOverhangMm;
                for (int k = 1; k <= ExtensionSteps; k++)
                {
                    float frac = k / (float)ExtensionSteps;
                    float z = knee.Z + frac * (zEnd - knee.Z);
                    points.Add(new Vector3(knee.X, knee.Y, z));
                    radii.Add(targets.OutletRadiusMm);
                    fades.Add(0f);
                }
            }
        }

        private static Voxels ConstructSweptTeardropVoxels(
            IReadOnlyList<Vector3> rawPoints,
            IReadOnlyList<float> rawFluidRadii,
            IReadOnlyList<float> rawCircularFades,
            int polarSteps,
            CrossSectionSpec section,
            StatorCoolingRingTargets targets,
            bool includeWallOffset)
        {
            const float MaxRingSpacingMm = 0.65f;
            SubdivideSweepDataIfNeeded(
                rawPoints,
                rawFluidRadii,
                rawCircularFades,
                MaxRingSpacingMm,
                out List<Vector3> points,
                out List<float> fluidRadii,
                out List<float> circularFades);

            int ringCount = points.Count;
            if (ringCount < 2)
                return new Voxels();

            // 1. Analytical tangents via central differences (forward/backward at endpoints)
            var tangents = new Vector3[ringCount];
            tangents[0] = SafeNormalize(points[1] - points[0], Vector3.UnitX);
            for (int i = 1; i < ringCount - 1; i++)
            {
                Vector3 diff = points[i + 1] - points[i - 1];
                tangents[i] = diff.LengthSquared() > 1e-10f
                    ? Vector3.Normalize(diff)
                    : SafeNormalize(points[i + 1] - points[i], tangents[i - 1]);
            }
            tangents[ringCount - 1] = SafeNormalize(points[ringCount - 1] - points[ringCount - 2], tangents[ringCount - 2]);

            // 2. Wang et al. (2008) Double-Reflection Rotation-Minimizing Frame (RMF)
            var normals = new Vector3[ringCount];
            var binormals = new Vector3[ringCount];

            normals[0] = BuildStablePerpendicular(tangents[0]);
            binormals[0] = Vector3.Normalize(Vector3.Cross(tangents[0], normals[0]));

            for (int i = 0; i < ringCount - 1; i++)
            {
                Vector3 v1 = points[i + 1] - points[i];
                float c1 = Vector3.Dot(v1, v1);
                if (c1 < 1e-10f)
                {
                    normals[i + 1] = normals[i];
                    binormals[i + 1] = binormals[i];
                    continue;
                }

                Vector3 rL = normals[i] - (2.0f / c1) * Vector3.Dot(v1, normals[i]) * v1;
                Vector3 tL = tangents[i] - (2.0f / c1) * Vector3.Dot(v1, tangents[i]) * v1;
                Vector3 v2 = tangents[i + 1] - tL;
                float c2 = Vector3.Dot(v2, v2);
                Vector3 nNext = c2 > 1e-10f
                    ? rL - (2.0f / c2) * Vector3.Dot(v2, rL) * v2
                    : rL;

                // Re-orthogonalize against T_{i+1} to eliminate numerical drift
                nNext -= Vector3.Dot(nNext, tangents[i + 1]) * tangents[i + 1];
                float nLenSq = nNext.LengthSquared();
                normals[i + 1] = nLenSq > 1e-10f
                    ? nNext / MathF.Sqrt(nLenSq)
                    : BuildStablePerpendicular(tangents[i + 1]);
                binormals[i + 1] = Vector3.Normalize(Vector3.Cross(tangents[i + 1], normals[i + 1]));
            }

            // 3. Evaluate cross-section ring vertices using world-space BuildDirection (+Z) teardrop profile
            var cosPhi = new float[polarSteps];
            var sinPhi = new float[polarSteps];
            float dPhi = 2.0f * MathF.PI / polarSteps;
            for (int j = 0; j < polarSteps; j++)
            {
                float phi = j * dPhi;
                cosPhi[j] = MathF.Cos(phi);
                sinPhi[j] = MathF.Sin(phi);
            }

            var ringVertices = new Vector3[ringCount * polarSteps];
            for (int i = 0; i < ringCount; i++)
            {
                Vector3 center = points[i];
                Vector3 tVec = tangents[i];
                Vector3 nVec = normals[i];
                Vector3 bVec = binormals[i];
                float rFluid = fluidRadii[i];
                float endFade = circularFades[i];
                float wallOffset = includeWallOffset ? EvaluateLocalWallThicknessMm(rFluid, targets) : 0f;
                int rowOffset = i * polarSteps;

                for (int j = 0; j < polarSteps; j++)
                {
                    Vector3 dirWorld = cosPhi[j] * nVec + sinPhi[j] * bVec;
                    float rTeardrop = section.Radius(rFluid, dirWorld, tVec, endFade);
                    ringVertices[rowOffset + j] = center + (rTeardrop + wallOffset) * dirWorld;
                }
            }

            // 4. Assemble watertight, consistently outward-wound PicoGK Mesh (mantle + start cap + end cap)
            // With right-handed (N, B, T) where B = T x N:
            //   (v01 - v00) x (v11 - v00) ~ (T x dir) x T = +dir (outward)
            //   Start cap (p0, v_{0,jNext}, v_{0,j}) -> normal -T_0 (outward)
            //   End cap   (p_{N-1}, v_{N-1,j}, v_{N-1,jNext}) -> normal +T_{N-1} (outward)
            using Mesh mesh = new();
            for (int i = 0; i < ringCount - 1; i++)
            {
                int row0 = i * polarSteps;
                int row1 = (i + 1) * polarSteps;
                for (int j = 0; j < polarSteps; j++)
                {
                    int jNext = (j + 1) % polarSteps;
                    Vector3 v00 = ringVertices[row0 + j];
                    Vector3 v01 = ringVertices[row0 + jNext];
                    Vector3 v10 = ringVertices[row1 + j];
                    Vector3 v11 = ringVertices[row1 + jNext];
                    mesh.nAddTriangle(v00, v01, v11);
                    mesh.nAddTriangle(v00, v11, v10);
                }
            }

            Vector3 startCenter = points[0];
            Vector3 endCenter = points[ringCount - 1];
            int lastRow = (ringCount - 1) * polarSteps;
            for (int j = 0; j < polarSteps; j++)
            {
                int jNext = (j + 1) % polarSteps;
                mesh.nAddTriangle(startCenter, ringVertices[jNext], ringVertices[j]);
                mesh.nAddTriangle(endCenter, ringVertices[lastRow + j], ringVertices[lastRow + jNext]);
            }

            return new Voxels(mesh);
        }

        private static void SubdivideSweepDataIfNeeded(
            IReadOnlyList<Vector3> rawPoints,
            IReadOnlyList<float> rawRadii,
            IReadOnlyList<float> rawFades,
            float maxStepMm,
            out List<Vector3> outPoints,
            out List<float> outRadii,
            out List<float> outFades)
        {
            outPoints = new List<Vector3>(rawPoints.Count);
            outRadii = new List<float>(rawPoints.Count);
            outFades = new List<float>(rawPoints.Count);

            if (rawPoints.Count == 0)
                return;

            outPoints.Add(rawPoints[0]);
            outRadii.Add(rawRadii[0]);
            outFades.Add(rawFades[0]);

            for (int i = 1; i < rawPoints.Count; i++)
            {
                Vector3 p0 = outPoints[^1];
                Vector3 p1 = rawPoints[i];
                float segLen = Vector3.Distance(p0, p1);
                if (segLen < 1e-5f)
                    continue;

                float r0 = outRadii[^1];
                float r1 = rawRadii[i];
                float f0 = outFades[^1];
                float f1 = rawFades[i];

                if (segLen <= maxStepMm)
                {
                    outPoints.Add(p1);
                    outRadii.Add(r1);
                    outFades.Add(f1);
                }
                else
                {
                    int subSteps = (int)MathF.Ceiling(segLen / maxStepMm);
                    for (int k = 1; k <= subSteps; k++)
                    {
                        float t = k / (float)subSteps;
                        outPoints.Add(Vector3.Lerp(p0, p1, t));
                        outRadii.Add(r0 + t * (r1 - r0));
                        outFades.Add(f0 + t * (f1 - f0));
                    }
                }
            }
        }

        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            float lenSq = v.LengthSquared();
            return lenSq > 1e-10f ? v / MathF.Sqrt(lenSq) : fallback;
        }

        private static Vector3 BuildStablePerpendicular(Vector3 tangent)
        {
            Vector3 refAxis = MathF.Abs(Vector3.Dot(tangent, Vector3.UnitZ)) < 0.9f
                ? Vector3.UnitZ
                : Vector3.UnitX;
            Vector3 ortho = refAxis - Vector3.Dot(refAxis, tangent) * tangent;
            return SafeNormalize(ortho, Vector3.UnitY);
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
