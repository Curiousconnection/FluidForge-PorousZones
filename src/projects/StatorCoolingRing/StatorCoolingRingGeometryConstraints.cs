using System;
using System.Collections.Generic;
using FluidForge.Core;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Pre-CFD packaging, bolt-clearance, HV-obstacle-clearance, and volume constraints for <c>StatorCoolingRing</c>.
    /// Short-circuits meshing and OpenFOAM solving for variants violating physical stator envelope limits.
    /// </summary>
    public sealed class StatorCoolingRingGeometryConstraints : IGeometryConstraintEvaluator
    {
        public const float DefaultMinFluidVolumeMm3 = 1000.0f;

        /// <summary>Minimum homotopy fraction for a repair-stage-4 projection to be simulated (plan section 10).</summary>
        public const float MinAcceptedHomotopyT = 0.5f;

        /// <inheritdoc />
        public IReadOnlyList<ConstraintEvaluation> EvaluateGeometryConstraints(ModelRecord record, ProjectConfig project)
        {
            ArgumentNullException.ThrowIfNull(record);
            ArgumentNullException.ThrowIfNull(project);

            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);

            // All 17 hard geometry gates come from one definition list (VascularGateEvaluator / VascularQualityLimits).
            string[] names = VascularGateEvaluator.GateNames;
            var values = new float[names.Length];
            bool missingAny = false;
            for (int i = 0; i < names.Length; i++)
            {
                values[i] = ReadMetric(record, names[i]);
                missingAny |= !float.IsFinite(values[i]);
            }

            // Allow pure-analytical constraint evaluation in tests even when PicoGK metrics weren't populated.
            if (missingAny && StatorCoolingRingParams.HasAllParameters(record, project))
            {
                Dictionary<string, float> mergedParams = BuildMergedParameters(record, project);
                StatorCoolingRingPackagingReport report =
                    StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(mergedParams, project);
                float[] analytical = VascularGateEvaluator.GetValues(report);
                for (int i = 0; i < names.Length; i++)
                {
                    if (!float.IsFinite(values[i]))
                        values[i] = analytical[i];
                }
            }

            float volume = ReadMetric(record, "Volume");
            float minFluidVolume = project.OptimizationTargets.TryGetValue("MinFluidVolumeMm3", out float mv) && float.IsFinite(mv)
                ? mv
                : DefaultMinFluidVolumeMm3;

            var constraints = new List<ConstraintEvaluation>(20);
            foreach (VascularGateResult gate in VascularGateEvaluator.Evaluate(values, targets))
            {
                constraints.Add(gate.IsLowerBound
                    ? ConstraintEvaluation.AtLeast(gate.Name, gate.Value, gate.Limit, isPreSolve: true)
                    : ConstraintEvaluation.AtMost(gate.Name, gate.Value, gate.Limit, isPreSolve: true));
            }
            constraints.AddRange(ConstraintEvaluation.InRange(
                "Volume", volume, minFluidVolume, targets.MaxFluidVolumeMm3, isPreSolve: true));

            // Safety-net projections (repair stage 4) are simulated only if they are a substantially new design
            // (plan section 10, rule 2a): t >= 0.5, otherwise GeometryInfeasible with continuous margin.
            float repairStage = ReadMetric(record, "RepairStage");
            float homotopyT = ReadMetric(record, "HomotopyT");
            if (float.IsFinite(repairStage) && repairStage >= 4f && float.IsFinite(homotopyT))
                constraints.Add(ConstraintEvaluation.AtLeast("HomotopyT", homotopyT, MinAcceptedHomotopyT, isPreSolve: true));

            float solidVolume = ReadMetric(record, "PrintableSolidVolume");
            if (float.IsFinite(solidVolume) && solidVolume > 0f)
            {
                constraints.Add(ConstraintEvaluation.AtMost(
                    "PrintableSolidVolume", solidVolume, targets.MaxPrintableSolidVolumeMm3, isPreSolve: true));
            }

            return constraints;
        }

        private static float ReadMetric(ModelRecord record, string name)
        {
            return record.PassiveParameters != null && record.PassiveParameters.TryGetValue(name, out float value)
                ? value
                : float.NaN;
        }

        private static Dictionary<string, float> BuildMergedParameters(ModelRecord record, ProjectConfig project)
        {
            var merged = new Dictionary<string, float>(StringComparer.Ordinal);
            if (project.BaseParameters != null)
            {
                foreach (var kvp in project.BaseParameters)
                    merged[kvp.Key] = kvp.Value;
            }
            if (record.ActiveParameters != null)
            {
                foreach (var kvp in record.ActiveParameters)
                    merged[kvp.Key] = kvp.Value;
            }
            return merged;
        }
    }
}
