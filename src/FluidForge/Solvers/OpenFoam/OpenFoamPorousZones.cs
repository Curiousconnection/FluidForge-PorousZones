using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using System.Text.RegularExpressions;
using FluidForge.Core;

namespace FluidForge.Solvers.OpenFoam
{
    /// <summary>
    /// Porous zones (<see cref="OpenFoamOptions.PorousZones"/>): writes <c>system/topoSetDict</c> and
    /// <c>constant/fvOptions</c> during case generation and runs <c>topoSet</c> once the mesh has passed its quality gate.
    /// Fork extension, see <c>README_FORK.md</c>.
    /// </summary>
    internal static class OpenFoamPorousZones
    {
        /// <summary>Factor applied to the axial coefficient when a transverse coefficient is left at 0.</summary>
        internal const float DefaultTransverseFactor = 1000f;

        /// <summary>Mesh metric prefix for the number of cells per zone (<c>PorousZoneCells_&lt;Name&gt;</c>).</summary>
        internal const string CellCountKeyPrefix = "PorousZoneCells_";

        internal const string TopoSetDictPath = "system/topoSetDict";
        internal const string FvOptionsPath = "constant/fvOptions";

        private static readonly Regex NamePattern = new("^[A-Za-z][A-Za-z0-9_]*$", RegexOptions.CultureInvariant);

        private static readonly Regex SetSizePattern = new(
            @"(?m)\b(?:cellSet|cellZoneSet)\s+(\S+)\s+now size\s+(\d+)", RegexOptions.CultureInvariant);

        private static string F(float value) => (value == 0f ? 0f : value).ToString("G7", CultureInfo.InvariantCulture);

        private static string Vec(Vector3 v) => $"({F(v.X)} {F(v.Y)} {F(v.Z)})";

        /// <summary>Millimetres to metres in double precision (80 mm -> "0.08", not "0.08000001").</summary>
        private static string Meters(float mm)
        {
            double m = mm * 0.001;
            return (m == 0.0 ? 0.0 : m).ToString("G7", CultureInfo.InvariantCulture);
        }

        private static string VecMeters(float[] mm) => $"({Meters(mm[0])} {Meters(mm[1])} {Meters(mm[2])})";

        internal static bool HasZones(OpenFoamOptions options) => options.PorousZones is { Count: > 0 };

        /// <summary>Checks every zone and throws a <c>[CONFIG]</c> error naming the first invalid setting.</summary>
        internal static void Validate(OpenFoamOptions options)
        {
            ArgumentNullException.ThrowIfNull(options);
            if (!HasZones(options)) return;

            var names = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < options.PorousZones.Count; i++)
            {
                string at = $"{OutputConventions.ConfigTag} solvers/openfoam.json PorousZones[{i}]";
                PorousZoneOptions zone = options.PorousZones[i]
                    ?? throw new InvalidOperationException($"{at} must not be null.");

                string name = (zone.Name ?? string.Empty).Trim();
                if (!NamePattern.IsMatch(name))
                {
                    throw new InvalidOperationException(
                        $"{at}.Name '{zone.Name}' must start with a letter and contain only letters, digits and underscores.");
                }
                if (!names.Add(name))
                    throw new InvalidOperationException($"{at}.Name '{name}' is used by more than one zone.");

                if (!string.Equals((zone.Shape ?? string.Empty).Trim(), PorousZoneOptions.CylinderShape, StringComparison.OrdinalIgnoreCase))
                {
                    throw new InvalidOperationException(
                        $"{at}.Shape '{zone.Shape}' is not supported; use \"{PorousZoneOptions.CylinderShape}\".");
                }

                Vector3 p1 = ReadPointMm(zone.Point1Mm, $"{at}.Point1Mm");
                Vector3 p2 = ReadPointMm(zone.Point2Mm, $"{at}.Point2Mm");
                if ((p2 - p1).Length() < 1e-3f)
                    throw new InvalidOperationException($"{at}: Point1Mm and Point2Mm must be different points (cylinder axis).");

                if (!float.IsFinite(zone.RadiusMm) || zone.RadiusMm <= 0f)
                    throw new InvalidOperationException($"{at}.RadiusMm must be finite and > 0 (got {zone.RadiusMm}).");

                RequireNonNegative(zone.DarcyAxial, $"{at}.DarcyAxial");
                RequireNonNegative(zone.DarcyTransverse, $"{at}.DarcyTransverse");
                RequireNonNegative(zone.ForchheimerAxial, $"{at}.ForchheimerAxial");
                RequireNonNegative(zone.ForchheimerTransverse, $"{at}.ForchheimerTransverse");
                if (zone.DarcyAxial <= 0f && zone.ForchheimerAxial <= 0f)
                    throw new InvalidOperationException($"{at} needs DarcyAxial > 0 or ForchheimerAxial > 0.");
            }
        }

        /// <summary>
        /// Writes <c>system/topoSetDict</c> and <c>constant/fvOptions</c> for the configured zones, or removes both files
        /// when no zone is configured (a stale <c>fvOptions</c> would reference a missing <c>cellZone</c>).
        /// </summary>
        internal static void WriteCaseFiles(string caseDir, OpenFoamOptions options)
        {
            if (!HasZones(options))
            {
                foreach (string rel in new[] { TopoSetDictPath, FvOptionsPath })
                {
                    string stale = Path.Combine(caseDir, rel.Replace('/', Path.DirectorySeparatorChar));
                    if (File.Exists(stale)) File.Delete(stale);
                }
                return;
            }

            Validate(options);
            OpenFoamCaseGenerator.WriteDictionaryWithOverrides(caseDir, TopoSetDictPath, BuildTopoSetDict(options), options);
            OpenFoamCaseGenerator.WriteDictionaryWithOverrides(caseDir, FvOptionsPath, BuildFvOptions(options), options);
        }

        /// <summary>
        /// Runs <c>topoSet</c> on the final (reconstructed) mesh and returns the cell count of every zone as mesh metrics.
        /// A zone without cells fails the mesh stage: the zone does not overlap the fluid domain.
        /// </summary>
        internal static Dictionary<string, float> CreateZones(IOpenFoamCommandRunner runner, string caseDir, OpenFoamOptions options)
        {
            var metrics = new Dictionary<string, float>();
            if (!HasZones(options)) return metrics;

            OpenFoamCommandResult result = runner.Run(caseDir, "topoSet", options, mpiCores: 1);
            if (result.ExitCode != 0)
            {
                throw new MeshGenerationException(
                    $"topoSet (porous zones) failed (ExitCode {result.ExitCode}): {OpenFoamSnappyMesher.FirstErrorLine(result.CombinedOutput)}");
            }

            Dictionary<string, int> sizes = ParseSetSizes(result.CombinedOutput);
            foreach (PorousZoneOptions zone in options.PorousZones)
            {
                string name = zone.Name.Trim();
                if (!sizes.TryGetValue(name, out int cells))
                {
                    SimulationLog.Warning($"Porous zone '{name}': cell count not found in the topoSet output; the zone could not be checked.");
                    continue;
                }

                metrics[CellCountKeyPrefix + name] = cells;
                if (cells == 0)
                {
                    throw new MeshGenerationException(
                        $"Porous zone '{name}' contains no mesh cells. Check Point1Mm, Point2Mm and RadiusMm against the fluid geometry.");
                }

                SimulationLog.Detail(string.Create(CultureInfo.InvariantCulture, $"Porous zone '{name}': {cells:N0} cells."));
            }

            return metrics;
        }

        /// <summary>Reads <c>cellSet|cellZoneSet &lt;name&gt; now size &lt;n&gt;</c> lines; the last value per set wins.</summary>
        internal static Dictionary<string, int> ParseSetSizes(string output)
        {
            var sizes = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
            if (string.IsNullOrEmpty(output)) return sizes;

            foreach (Match m in SetSizePattern.Matches(output))
            {
                if (int.TryParse(m.Groups[2].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int n))
                    sizes[m.Groups[1].Value] = n;
            }
            return sizes;
        }

        /// <summary>Local frame of a zone: <c>e1</c> along the axis, <c>e2</c> perpendicular to it.</summary>
        internal static (Vector3 E1, Vector3 E2) ResolveAxes(PorousZoneOptions zone)
        {
            Vector3 e1 = Vector3.Normalize(ReadPointMm(zone.Point2Mm, "Point2Mm") - ReadPointMm(zone.Point1Mm, "Point1Mm"));

            // Global axis least aligned with e1, made orthogonal to it.
            Vector3 helper = MathF.Abs(e1.X) <= MathF.Abs(e1.Y) && MathF.Abs(e1.X) <= MathF.Abs(e1.Z)
                ? Vector3.UnitX
                : MathF.Abs(e1.Y) <= MathF.Abs(e1.Z) ? Vector3.UnitY : Vector3.UnitZ;
            Vector3 e2 = Vector3.Normalize(helper - Vector3.Dot(helper, e1) * e1);
            return (e1, e2);
        }

        /// <summary>Coefficient vector in the local frame <c>(axial, transverse, transverse)</c>.</summary>
        internal static Vector3 LocalCoefficients(float axial, float transverse)
        {
            float t = transverse > 0f ? transverse : DefaultTransverseFactor * axial;
            return new Vector3(axial, t, t);
        }

        private static string BuildTopoSetDict(OpenFoamOptions options)
        {
            var sb = new StringBuilder();
            OpenFoamCaseGenerator.AppendFoamHeader(sb, "dictionary", "system", "topoSetDict");
            sb.AppendLine("// Porous zones (FluidForge fork extension, README_FORK.md): cells with centre inside each cylinder.");
            sb.AppendLine("actions");
            sb.AppendLine("(");
            foreach (PorousZoneOptions zone in options.PorousZones)
            {
                string name = zone.Name.Trim();
                sb.AppendLine("    {");
                sb.AppendLine($"        name    {name}Cells;");
                sb.AppendLine("        type    cellSet;");
                sb.AppendLine("        action  new;");
                sb.AppendLine("        source  cylinderToCell;");
                sb.AppendLine($"        point1  {VecMeters(zone.Point1Mm)};");
                sb.AppendLine($"        point2  {VecMeters(zone.Point2Mm)};");
                sb.AppendLine($"        radius  {Meters(zone.RadiusMm)};");
                sb.AppendLine("    }");
                sb.AppendLine("    {");
                sb.AppendLine($"        name    {name};");
                sb.AppendLine("        type    cellZoneSet;");
                sb.AppendLine("        action  new;");
                sb.AppendLine("        source  setToCellZone;");
                sb.AppendLine($"        set     {name}Cells;");
                sb.AppendLine("    }");
            }
            sb.AppendLine(");");
            OpenFoamCaseGenerator.AppendFoamFooter(sb);
            return sb.ToString();
        }

        private static string BuildFvOptions(OpenFoamOptions options)
        {
            var sb = new StringBuilder();
            OpenFoamCaseGenerator.AppendFoamHeader(sb, "dictionary", "constant", "fvOptions");
            sb.AppendLine("// Porous zones (FluidForge fork extension, README_FORK.md).");
            sb.AppendLine("// Momentum sink S = -(mu*d + rho*|U|*f/2)*U, d and f in the local frame (e1 = cylinder axis).");
            foreach (PorousZoneOptions zone in options.PorousZones)
            {
                string name = zone.Name.Trim();
                (Vector3 e1, Vector3 e2) = ResolveAxes(zone);
                Vector3 d = LocalCoefficients(zone.DarcyAxial, zone.DarcyTransverse);
                Vector3 f = LocalCoefficients(zone.ForchheimerAxial, zone.ForchheimerTransverse);

                sb.AppendLine();
                sb.AppendLine(name);
                sb.AppendLine("{");
                sb.AppendLine("    type            explicitPorositySource;");
                sb.AppendLine("    active          true;");
                sb.AppendLine();
                sb.AppendLine("    explicitPorositySourceCoeffs");
                sb.AppendLine("    {");
                sb.AppendLine("        selectionMode   cellZone;");
                sb.AppendLine($"        cellZone        {name};");
                sb.AppendLine();
                sb.AppendLine("        type            DarcyForchheimer;");
                sb.AppendLine();
                sb.AppendLine($"        d               {Vec(d)};");
                sb.AppendLine($"        f               {Vec(f)};");
                sb.AppendLine();
                sb.AppendLine("        coordinateSystem");
                sb.AppendLine("        {");
                sb.AppendLine($"            origin      {VecMeters(zone.Point1Mm)};");
                sb.AppendLine($"            e1          {Vec(e1)};");
                sb.AppendLine($"            e2          {Vec(e2)};");
                sb.AppendLine("        }");
                sb.AppendLine("    }");
                sb.AppendLine("}");
            }
            OpenFoamCaseGenerator.AppendFoamFooter(sb);
            return sb.ToString();
        }

        private static Vector3 ReadPointMm(float[]? values, string label)
        {
            if (values == null || values.Length != 3 || values.Any(v => !float.IsFinite(v)))
            {
                throw new InvalidOperationException(
                    $"{label} must be an array of three finite numbers [x, y, z] in mm.");
            }
            return new Vector3(values[0], values[1], values[2]);
        }

        private static void RequireNonNegative(float value, string label)
        {
            if (!float.IsFinite(value) || value < 0f)
                throw new InvalidOperationException($"{label} must be finite and >= 0 (got {value}).");
        }
    }
}
