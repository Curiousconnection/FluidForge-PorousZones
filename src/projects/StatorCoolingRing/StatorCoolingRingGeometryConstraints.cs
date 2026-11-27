using System;
using System.Collections.Generic;
using FluidForge.Core;

namespace FluidForge.Projects.StatorCoolingRing
{
    /// <summary>
    /// Pre-CFD hard geometric constraint evaluator for <c>StatorCoolingRing</c> (v5 kernel: 10 hard gates + volume limits).
    /// Short-circuits meshing and OpenFOAM solving for variants violating physical stator envelope or manufacturability limits.
    /// </summary>
    public sealed class StatorCoolingRingGeometryConstraints : IGeometryConstraintEvaluator
    {
        public const float DefaultMinFluidVolumeMm3 = 1000.0f;

        /// <inheritdoc />
        public IReadOnlyList<ConstraintEvaluation> EvaluateGeometryConstraints(ModelRecord record, ProjectConfig project)
        {
            ArgumentNullException.ThrowIfNull(record);
            ArgumentNullException.ThrowIfNull(project);

            StatorCoolingRingTargets targets = StatorCoolingRingTargets.FromProject(project);

            string[] names = VascularGateEvaluator.GateNames;
            var values = new float[names.Length];
            bool missingAny = false;
            for (int i = 0; i < names.Length; i++)
            {
                values[i] = ReadMetric(record, names[i]);
                missingAny |= !float.IsFinite(values[i]);
            }

            StatorCoolingRingPackagingReport? analyticalReport = null;
            if (missingAny && StatorCoolingRingParams.HasAllParameters(record, project))
            {
                Dictionary<string, float> mergedParams = BuildMergedParameters(record, project);
                StatorCoolingRingPackagingReport report =
                    StatorCoolingRingVascularEngine.EvaluateAnalyticalPackaging(mergedParams, project);
                analyticalReport = report;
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

            var constraints = new List<ConstraintEvaluation>(14);
            VascularGateResult[] gates = analyticalReport.HasValue && !HasAllFiniteMetrics(record, names)
                ? VascularGateEvaluator.Evaluate(analyticalReport.Value, targets)
                : VascularGateEvaluator.Evaluate(values, targets);

            foreach (VascularGateResult gate in gates)
            {
                constraints.Add(gate.IsLowerBound
                    ? ConstraintEvaluation.AtLeast(gate.Name, gate.Value, gate.Limit, isPreSolve: true)
                    : ConstraintEvaluation.AtMost(gate.Name, gate.Value, gate.Limit, isPreSolve: true));
            }

            constraints.AddRange(ConstraintEvaluation.InRange(
                "Volume", volume, minFluidVolume, targets.MaxFluidVolumeMm3, isPreSolve: true));

            float solidVolume = ReadMetric(record, "PrintableSolidVolume");
            if (float.IsFinite(solidVolume) && solidVolume > 0f)
            {
                constraints.Add(ConstraintEvaluation.AtMost(
                    "PrintableSolidVolume", solidVolume, targets.MaxPrintableSolidVolumeMm3, isPreSolve: true));
            }

            return constraints;
        }

        private static bool HasAllFiniteMetrics(ModelRecord record, string[] names)
        {
            for (int i = 0; i < names.Length; i++)
            {
                if (!float.IsFinite(ReadMetric(record, names[i])))
                    return false;
            }
            return true;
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
