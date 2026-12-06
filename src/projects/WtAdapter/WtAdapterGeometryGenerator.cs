using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using FluidForge.Core;

namespace FluidForge.Projects.WtAdapter
{
    /// <summary>
    /// Fluid domain of the window-to-heat-exchanger transition (<see cref="WtAdapterSurface"/>): writes the combined
    /// STL, one STL per patch (<c>inlet</c>, <c>wall</c>, <c>outlet_01</c> ... <c>outlet_19</c>) and reports geometry
    /// metrics. Fork project, see <c>README_FORK.md</c> and <c>Anforderungen.md</c>.
    /// </summary>
    public sealed class WtAdapterGeometryGenerator : IGeometryGenerator
    {
        private readonly WtAdapterDimensions _dims;
        private readonly WtAdapterPrintSettings _print;
        private readonly bool _exportPrintable;

        public WtAdapterGeometryGenerator(ProjectConfig? project = null)
        {
            _dims = ReadDimensions(project);
            _print = ReadPrintSettings(project);
            _exportPrintable = project?.OptimizationTargets != null
                && project.OptimizationTargets.TryGetValue("ExportPrintableSolid", out float flag) && flag >= 0.5f;
            _vaneCount = project?.OptimizationTargets != null && project.OptimizationTargets.TryGetValue("VaneCount", out float vc)
                ? Math.Clamp((int)MathF.Round(vc), 0, 2)
                : 0;
            _vaneThicknessMm = project?.OptimizationTargets != null
                && project.OptimizationTargets.TryGetValue("VaneThicknessMm", out float vt) && vt > 0f ? vt : 2.0f;
        }

        private readonly int _vaneCount;
        private readonly float _vaneThicknessMm;

        internal WtAdapterPrintSettings PrintSettings => _print;

        private static WtAdapterPrintSettings ReadPrintSettings(ProjectConfig? project)
        {
            var p = new WtAdapterPrintSettings();
            if (project?.OptimizationTargets == null) return p;
            float Get(string key, float fallback) =>
                project.OptimizationTargets.TryGetValue(key, out float v) && float.IsFinite(v) && v > 0f ? v : fallback;
            return p with
            {
                WallMm = Get("WallThicknessMm", p.WallMm),
                SpigotLengthMm = Get("SpigotLengthMm", p.SpigotLengthMm),
                SpigotClearanceMm = Get("SpigotClearanceMm", p.SpigotClearanceMm),
                SleeveLengthMm = Get("SleeveLengthMm", p.SleeveLengthMm),
                SleeveClearanceMm = Get("SleeveClearanceMm", p.SleeveClearanceMm),
                StopLedgeMm = Get("StopLedgeMm", p.StopLedgeMm),
                SpigotWallMm = Get("SpigotWallMm", p.SpigotWallMm)
            };
        }

        internal WtAdapterDimensions Dimensions => _dims;

        /// <inheritdoc />
        public GeometryResult GenerateAndExport(
            int iteration,
            int variant,
            Dictionary<string, float> parameters,
            string outputDirectory,
            SimulationConfig config)
        {
            var shape = new WtAdapterShape(
                Read(parameters, "LengthMm"),
                Read(parameters, "ExpansionExponentY"),
                Read(parameters, "ExpansionExponentZ"),
                Read(parameters, "CornerExponent"));

            WtAdapterSurfaceResult surface = WtAdapterSurface.Build(shape, _dims);
            float ductVolume = MeshMetrics.Volume(surface.Patches.Values.SelectMany(p => p).ToList());

            // Guide vanes: separate closed bodies in the wall patch (snappyHexMesh cuts them out of the fluid).
            WtAdapterVaneSet? vaneSet = WtAdapterVanes.FromParameters(_vaneCount, parameters, _vaneThicknessMm);
            List<List<StlTriangle>> vaneBodies = vaneSet == null
                ? new List<List<StlTriangle>>()
                : WtAdapterVanes.Build(shape, _dims, vaneSet);
            float vaneVolume = 0f;
            foreach (List<StlTriangle> body in vaneBodies)
            {
                surface.Patches[WtAdapterSurface.WallPatch].AddRange(body);
                vaneVolume += MeshMetrics.Volume(body);
            }

            List<StlTriangle> all = surface.Patches.Values.SelectMany(p => p).ToList();

            (int openEdges, int nonManifold) = MeshMetrics.CountBoundaryAndNonManifoldEdges(all);
            if (openEdges != 0 || nonManifold != 0)
            {
                throw new InvalidOperationException(
                    $"[GEOMETRY] WtAdapter fluid surface is not watertight: openEdges={openEdges}, nonManifoldEdges={nonManifold}.");
            }

            Directory.CreateDirectory(outputDirectory);
            string baseName = $"Model_Gen{iteration}_Var{variant}";
            string combined = Path.Combine(outputDirectory, $"{baseName}.stl");
            StlWriter.WriteBinary(combined, all);

            var result = new GeometryResult
            {
                Kind = GeometryKind.SurfaceStl,
                StlPath = combined,
                FluidSeedPoint = surface.FluidSeedPoint,
                MeshUnit = "mm"
            };

            var named = new Dictionary<string, IReadOnlyList<StlTriangle>>(StringComparer.OrdinalIgnoreCase);
            foreach ((string name, List<StlTriangle> tris) in surface.Patches)
            {
                string path = Path.Combine(outputDirectory, $"{baseName}_{name}.stl");
                StlWriter.WriteBinary(path, tris);
                result.AddSurfacePatch(name, path);
                named[name] = tris;
                result.AddMetric($"PatchArea_{name}", tris.Sum(WtAdapterSurface.Area), MetricScaling.Area);
            }
            StlWriter.WriteAsciiMultiSolid(Path.Combine(outputDirectory, $"{baseName}_multisolid.stl"), named);

            // Exact port areas (the inlet is a superellipse, not a circle): the case generator derives the inlet
            // velocity from PortArea_inlet when InletCondition = VolumetricFlowRate.
            result.AddMetric($"PortArea_{WtAdapterSurface.InletPatch}", surface.InletAreaMm2, MetricScaling.Area);
            for (int i = 0; i < surface.OutletAreasMm2.Count; i++)
                result.AddMetric($"PortArea_{WtAdapterSurface.OutletPatch(i + 1)}", surface.OutletAreasMm2[i], MetricScaling.Area);

            MeshMeasurement measurement = MeshMetrics.Measure(all);
            result.AddMetric("Volume", ductVolume - vaneVolume, MetricScaling.Volume);
            result.AddMetric("VaneCount", vaneBodies.Count, MetricScaling.None);
            result.AddMetric("SurfaceArea", measurement.SurfaceArea, MetricScaling.Area);
            result.AddMetric("AdapterWallArea", surface.AdapterWallAreaMm2, MetricScaling.Area);
            result.AddMetric("AdapterLengthMm", shape.LengthMm, MetricScaling.Linear);

            if (_exportPrintable)
            {
                List<StlTriangle> solid = WtAdapterPrintable.Build(shape, _dims, _print);
                foreach (List<StlTriangle> body in vaneBodies) solid.AddRange(body); // overlapping shells, merged by the slicer
                StlWriter.WriteBinary(Path.Combine(outputDirectory, $"{baseName}_printable.stl"), solid);
                result.AddMetric("PrintableVolume", MeshMetrics.Volume(solid), MetricScaling.Volume);
            }

            float meanOutlet = surface.OutletAreasMm2.Average();
            float spread = (surface.OutletAreasMm2.Max() - surface.OutletAreasMm2.Min()) / meanOutlet;
            result.AddMetric("OutletAreaSpread", spread, MetricScaling.None);
            return result;
        }

        private static WtAdapterDimensions ReadDimensions(ProjectConfig? project)
        {
            var d = new WtAdapterDimensions();
            if (project?.OptimizationTargets == null) return d;

            float Get(string key, float fallback)
            {
                if (!project.OptimizationTargets.TryGetValue(key, out float v)) return fallback;
                if (!float.IsFinite(v) || v <= 0f)
                {
                    throw new InvalidOperationException(
                        $"{OutputConventions.ConfigTag} WtAdapter OptimizationTargets.{key} must be finite and > 0 (got {v}).");
                }
                return v;
            }

            return d with
            {
                InletHalfWidthMm = 0.5f * Get("InletWidthMm", 2f * d.InletHalfWidthMm),
                InletSquareness = Get("InletSquareness", d.InletSquareness),
                ExchangerRadiusMm = 0.5f * Get("ExchangerDiameterMm", 2f * d.ExchangerRadiusMm),
                ExchangerLengthMm = Get("ExchangerLengthMm", d.ExchangerLengthMm),
                InletStubMm = Get("InletStubMm", d.InletStubMm),
                StubHalfWidthMm = project.OptimizationTargets.ContainsKey("InletStubWidthMm")
                    ? 0.5f * Get("InletStubWidthMm", 2f * d.InletHalfWidthMm)
                    : 0f
            };
        }

        private static float Read(Dictionary<string, float> parameters, string name)
        {
            if (parameters.TryGetValue(name, out float value)) return value;

            throw new InvalidOperationException(
                $"[GEOMETRY] Missing parameter '{name}' for WtAdapter. Add it to BaseParameters and ParameterBounds in project.json.");
        }
    }
}
