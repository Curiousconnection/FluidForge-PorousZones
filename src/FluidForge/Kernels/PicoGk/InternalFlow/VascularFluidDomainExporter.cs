using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;
using PicoGK;

namespace FluidForge.Kernels.PicoGk.InternalFlow
{
    /// <summary>
    /// Turns any synthesized vascular network into a CFD-ready multi-patch fluid domain without project code:
    /// sweeps the fluid with <see cref="VascularVoxelBuilder"/> (straight overhang past every port), cuts each port with a
    /// local planar cutter perpendicular to its bore and exports watertight per-patch STLs via
    /// <see cref="MultiPatchFluidExporter"/>. Patch names follow the OpenFOAM case generator defaults: a single inlet is
    /// <c>inlet</c> (several inlets <c>inlet_01</c>, ...), outlets are <c>outlet_01</c>, ... in port order.
    /// </summary>
    public static class VascularFluidDomainExporter
    {
        /// <summary>Default fluid sweep options for CFD export (overhang 5 mm, 64 polar steps, light final smoothing).</summary>
        public static VascularVoxelBuildOptions CfdFluidDefault { get; } = new(
            PortOverhangMm: 5.0f,
            PolarSteps: 64,
            MaxRingSpacingMm: 0.65f,
            EnableSmoothJunctionBlends: true,
            FinalSmoothMm: 0.45f,
            IncludeWallOffset: false);

        /// <summary>Planar port patches derived from the problem ports (outward normal = −inward tangent).</summary>
        public static IReadOnlyList<FlowPort> BuildFlowPorts(VascularProblemSpec problem)
        {
            ArgumentNullException.ThrowIfNull(problem);
            var ports = new List<FlowPort>(problem.Inlets.Count + problem.Outlets.Count);
            for (int i = 0; i < problem.Inlets.Count; i++)
            {
                VascularPort p = problem.Inlets[i];
                string name = problem.Inlets.Count == 1 ? "inlet" : $"inlet_{i + 1:D2}";
                ports.Add(new FlowPort(name, p.Position, -Vector3.Normalize(p.InwardTangent), p.RadiusMm));
            }
            for (int k = 0; k < problem.Outlets.Count; k++)
            {
                VascularPort p = problem.Outlets[k];
                ports.Add(new FlowPort($"outlet_{k + 1:D2}", p.Position, -Vector3.Normalize(p.InwardTangent), p.RadiusMm));
            }
            return ports;
        }

        /// <summary>A point strictly inside the fluid: on the straight bore of the first inlet, one radius deep.</summary>
        public static Vector3 FluidSeedPoint(VascularProblemSpec problem)
        {
            ArgumentNullException.ThrowIfNull(problem);
            if (problem.Inlets.Count == 0) throw new ArgumentException("Problem has no inlet.", nameof(problem));
            VascularPort inlet = problem.Inlets[0];
            float depth = MathF.Max(1.0f, MathF.Min(inlet.RadiusMm, MathF.Max(inlet.StraightLeadInMm, 1.0f)));
            return inlet.Position + Vector3.Normalize(inlet.InwardTangent) * depth;
        }

        /// <summary>
        /// Builds, trims and exports the fluid domain of <paramref name="graph"/>; returns the export result
        /// (combined STL, per-patch STLs, multi-solid STL, patch areas, mesh measurement).
        /// </summary>
        public static InternalFlowExportResult Export(
            VascularTopologyGraph graph,
            VascularProblemSpec problem,
            string outputDirectory,
            string baseName,
            VascularVoxelBuildOptions? options = null)
        {
            ArgumentNullException.ThrowIfNull(graph);
            ArgumentNullException.ThrowIfNull(problem);
            VascularVoxelBuildOptions opts = options ?? CfdFluidDefault;
            IReadOnlyList<FlowPort> ports = BuildFlowPorts(problem);

            using Voxels fluid = VascularVoxelBuilder.BuildFluidVoxels(graph, problem, opts);
            Voxels trimmed = new(fluid);
            try
            {
                // One local cutter per port (bore radius + 3 mm wide, overhang + smoothing + 2 mm deep): a global
                // half-space cutter could clip channels near curved or adjacent walls.
                float depth = opts.PortOverhangMm + opts.FinalSmoothMm + 2.0f;
                foreach (FlowPort port in ports)
                {
                    Voxels next = MultiPatchFluidExporter.TrimWithPortPlanes(
                        trimmed, new[] { port }, cutterThicknessMm: depth, cutterHalfWidthMm: port.RadiusMm + 3.0f);
                    trimmed.Dispose();
                    trimmed = next;
                }

                return MultiPatchFluidExporter.Export(
                    trimmed, ports, FluidSeedPoint(problem), outputDirectory, baseName, trimPorts: false, applySmoothing: false);
            }
            finally
            {
                trimmed.Dispose();
            }
        }

        /// <summary>
        /// Exports the printable wall shell (outer envelope with <see cref="VascularProblemSpec.WallThicknessEvaluator"/>
        /// minus the fluid, cut flush at every port plane, ports open) as one binary STL; mesh dust below
        /// <see cref="StlComponentFilter.DefaultMinComponentVolumeMm3"/> is dropped. Returns the solid volume in mm³
        /// (0 if nothing remains).
        /// </summary>
        public static float ExportShell(
            VascularTopologyGraph graph,
            VascularProblemSpec problem,
            string outputStlPath,
            VascularVoxelBuildOptions? options = null)
        {
            ArgumentNullException.ThrowIfNull(graph);
            ArgumentNullException.ThrowIfNull(problem);
            ArgumentException.ThrowIfNullOrWhiteSpace(outputStlPath);
            VascularVoxelBuildOptions opts = options ?? CfdFluidDefault;
            IReadOnlyList<FlowPort> ports = BuildFlowPorts(problem);

            using Voxels shell = VascularVoxelBuilder.BuildShellVoxels(graph, problem, opts with { FinalSmoothMm = 0.0f });
            using Voxels fluid = VascularVoxelBuilder.BuildFluidVoxels(graph, problem, opts);
            Voxels solid = shell.voxBoolSubtract(fluid);
            try
            {
                float depth = opts.PortOverhangMm + opts.FinalSmoothMm + 2.0f;
                foreach (FlowPort port in ports)
                {
                    float wall = problem.EvaluateWallThickness(port.RadiusMm);
                    Voxels next = MultiPatchFluidExporter.TrimWithPortPlanes(
                        solid, new[] { port }, cutterThicknessMm: depth, cutterHalfWidthMm: port.RadiusMm + wall + 3.0f);
                    solid.Dispose();
                    solid = next;
                }

                using Mesh mesh = new(solid);
                var clean = new List<StlTriangle>();
                foreach (StlTriangle t in PicoGkMeshMetrics.ToTriangles(mesh))
                    if (t.A != t.B && t.B != t.C && t.C != t.A) clean.Add(t);
                List<StlTriangle> kept = StlComponentFilter.RemoveDust(clean, StlComponentFilter.DefaultMinComponentVolumeMm3, out _);
                if (kept.Count == 0) return 0f;
                StlWriter.WriteBinary(outputStlPath, kept);
                return MeshMetrics.Measure(kept).Volume;
            }
            finally
            {
                solid.Dispose();
            }
        }
    }
}
